use core::{marker::PhantomData, mem};

use embassy_futures::join::join;
use embassy_time::WithTimeout;
use foa::{
    ReceivedFrame, TxBuffer,
    esp_wifi_hal::{
        ll::EdcaAccessCategory,
        prelude::{RxFilterBank, TxMacParameters, TxPlcpParameters},
    },
};
use ieee80211::{
    common::{
        AssociationID, CapabilitiesInformation, IEEE80211AuthenticationAlgorithmNumber,
        IEEE80211StatusCode, SequenceControl,
    },
    element_chain,
    elements::{SSIDElement, rsn::RsnElement},
    mac_parser::MACAddress,
    mgmt_frame::{
        AssociationRequestFrame, AssociationResponseFrame, AuthenticationFrame,
        ManagementFrameHeader,
        body::{AssociationRequestBody, AuthenticationBody},
    },
    scroll::{Pread, Pwrite},
};

use crate::{
    ConnectionConfig, SecurityConfig, StaError, StaTxRx,
    bss::BSS,
    operations::{DEFAULT_SUPPORTED_RATES, DEFAULT_XRATES},
    rx_router::{StaRxRouterEndpoint, StaRxRouterOperation, StaRxRouterScopedOperation},
    util::HexWrapper,
};

pub struct ConnectionParameters<'a> {
    pub config: ConnectionConfig,
    pub own_address: MACAddress,
    #[allow(unused)]
    pub credentials: Option<crate::Credentials<'a>>,
}

/// Connecting to an AP.
struct ConnectionOperation<'foa, 'vif, 'params> {
    sta_tx_rx: &'params StaTxRx<'foa, 'vif>,
    connection_parameters: &'params ConnectionParameters<'params>,
}
#[cfg(feature = "rsn")]
mod private {
    use core::marker::PhantomData;

    use foa::{
        RetryBehaviour, TxBuffer, TxReturnData,
        esp_wifi_hal::{
            ll::EdcaAccessCategory,
            prelude::{TxMacParameters, TxPlcpParameters},
        },
    };
    use ieee80211::{
        common::{DataFrameSubtype, FCFFlags, SequenceControl},
        crypto::{
            EapolSerdeError, derive_ptk, deserialize_eapol_data_frame,
            eapol::{EapolKeyFrame, KeyDescriptorVersion, KeyInformation},
            partition_ptk, serialize_eapol_data_frame,
        },
        data_frame::{DataFrame, header::DataFrameHeader},
        element_chain,
        elements::{
            kde::GtkKde,
            rsn::{IEEE80211CipherSuiteSelector, RsnElement},
        },
        mac_parser::MACAddress,
        scroll::{self, ctx::TryIntoCtx},
    };
    use llc_rs::{EtherType, SnapLlcFrame};

    use crate::{
        BSS, StaError, StaTxRx,
        rsn::{
            GTK_LENGTH, PMK_LENGTH, PTK_LENGTH, SecurityAssociations,
            TransientKeySecurityAssociation, WPA2_PSK_AKM,
        },
        rx_router::{StaRxRouterOperation, StaRxRouterScopedOperation},
        util::HexWrapper,
    };

    impl<'foa, 'vif, 'params> super::ConnectionOperation<'foa, 'vif, 'params> {
        /// Transmit an EAPOL key frame, with the specified parameters.
        pub(crate) async fn send_eapol_key_frame<
            'a,
            KeyMic: AsRef<[u8]>,
            ElementContainer: TryIntoCtx<(), Error = scroll::Error>,
        >(
            sta_tx_rx: &StaTxRx<'_, '_>,
            bssid: MACAddress,
            own_address: MACAddress,
            payload: EapolKeyFrame<'a, KeyMic, ElementContainer>,
            kck: Option<&[u8; 16]>,
            kek: Option<&[u8; 16]>,
        ) -> Result<(), StaError> {
            let data_frame = DataFrame {
                header: DataFrameHeader {
                    subtype: DataFrameSubtype::Data,
                    fcf_flags: FCFFlags::new().with_to_ds(true),
                    address_1: bssid,
                    address_2: own_address,
                    address_3: bssid,
                    sequence_control: SequenceControl::new(),
                    ..Default::default()
                },
                payload: Some(SnapLlcFrame {
                    oui: [0u8; 3],
                    ether_type: EtherType::Eapol,
                    payload,
                    _phantom: PhantomData,
                }),
                _phantom: PhantomData,
            };
            let mut tx_buffer = sta_tx_rx.tx_endpoint.alloc_tx_buf().await;
            let (buffer, temp_buffer) = tx_buffer.split_at_mut(500);
            let written =
                serialize_eapol_data_frame(kck, kek, data_frame, buffer, temp_buffer).unwrap();
            let res = sta_tx_rx
                .tx_endpoint
                .transmit_edca(
                    EdcaAccessCategory::default(),
                    tx_buffer,
                    written,
                    TxPlcpParameters {
                        rate: sta_tx_rx.phy_rate(),
                        ..Default::default()
                    },
                    TxMacParameters {
                        override_seq_num: true,
                        wait_for_ack: true,
                        ..Default::default()
                    },
                    RetryBehaviour::RetryUntil(7),
                )
                .wait_for_completion()
                .await;
            if matches!(res, Some(TxReturnData { result: Err(_), .. })) {
                debug!("4WHS step timeout.");
                Err(StaError::AckTimeout)
            } else {
                Ok(())
            }
        }
        /// Wait for message 1 to arrive and process it accordingly.
        async fn process_message_1(
            router_operation: &StaRxRouterScopedOperation<'foa, 'vif, 'params>,
            key_replay_counter: &mut u64,
        ) -> [u8; 32] {
            loop {
                let mut frame = router_operation.receive().await;
                let eapol_key_frame = match deserialize_eapol_data_frame(
                    None,
                    None,
                    frame.mpdu_buffer_mut(),
                    &mut [],
                    WPA2_PSK_AKM,
                    false,
                ) {
                    Ok(eapol_key_frame) => eapol_key_frame,
                    Err(EapolSerdeError::InvalidMic) => {
                        debug!("Message 1 MIC failure");
                        continue;
                    }
                    Err(error) => {
                        debug!(
                            "Another error occured. Frame: {} EAPOL len: {} Error: {:?}",
                            HexWrapper(frame.mpdu_buffer()),
                            frame.mpdu_buffer().len() - 24 - 8,
                            defmt_or_log::Debug2Format(&error)
                        );
                        continue;
                    }
                };
                let key_information = eapol_key_frame.key_information;
                if !(key_information.key_descriptor_version() == KeyDescriptorVersion::AesHmacSha1
                    && key_information.is_pairwise()
                    && key_information.key_ack())
                {
                    debug!("Key information didn't match message 1.");
                    continue;
                }
                *key_replay_counter = eapol_key_frame.key_replay_counter;
                break eapol_key_frame.key_nonce;
            }
        }
        fn send_message_2(
            &self,
            bss: &'params BSS,
            kck: &[u8; 16],
            supplicant_nonce: &[u8; 32],
            key_replay_counter: u64,
        ) -> impl Future<Output = Result<(), StaError>> {
            Self::send_eapol_key_frame(
                self.sta_tx_rx,
                bss.bssid,
                self.connection_parameters.own_address,
                EapolKeyFrame {
                    key_information: KeyInformation::new()
                        .with_is_pairwise(true)
                        .with_key_mic(true)
                        .with_key_descriptor_version(KeyDescriptorVersion::AesHmacSha1),
                    key_length: 16,
                    key_replay_counter,
                    key_nonce: *supplicant_nonce,
                    key_mic: [0x00u8; WPA2_PSK_AKM.key_mic_len().unwrap()].as_slice(),
                    key_data: element_chain! {
                        RsnElement::WPA2_PERSONAL
                    },
                    ..Default::default()
                },
                Some(kck),
                None,
            )
        }
        async fn process_message_3(
            router_operation: &StaRxRouterScopedOperation<'foa, 'vif, 'params>,
            mut scratch_buffer: TxBuffer<'_>,
            kck: &[u8; 16],
            kek: &[u8; 16],
            key_replay_counter: &mut u64,
        ) -> TransientKeySecurityAssociation<GTK_LENGTH, false> {
            loop {
                let mut frame = router_operation.receive().await;
                let eapol_key_frame = match deserialize_eapol_data_frame(
                    Some(kck),
                    Some(kek),
                    frame.mpdu_buffer_mut(),
                    scratch_buffer.as_mut_slice(),
                    WPA2_PSK_AKM,
                    false,
                ) {
                    Ok(eapol_key_frame) => eapol_key_frame,
                    Err(EapolSerdeError::InvalidMic) => {
                        debug!("Message 3 MIC failure");
                        continue;
                    }
                    Err(_) => {
                        debug!(
                            "Another error occured. Frame: {}",
                            HexWrapper(frame.mpdu_buffer())
                        );
                        continue;
                    }
                };
                let key_information = eapol_key_frame.key_information;
                if !(key_information.key_descriptor_version() == KeyDescriptorVersion::AesHmacSha1
                    && key_information.is_pairwise()
                    && key_information.key_ack()
                    && key_information.secure()
                    && key_information.install()
                    && key_information.key_mic()
                    && key_information.encrypted_key_data())
                {
                    debug!("Key information didn't match message 3.");
                    continue;
                }
                *key_replay_counter = eapol_key_frame.key_replay_counter;
                let Some(gtk_kde) = eapol_key_frame.key_data.get_first_element::<GtkKde>() else {
                    debug!(
                        "No GTK KDE present. Key Data: {}",
                        HexWrapper(eapol_key_frame.key_data.bytes)
                    );
                    continue;
                };
                break TransientKeySecurityAssociation::new(
                    gtk_kde.gtk.try_into().unwrap(),
                    gtk_kde.gtk_info.key_id(),
                );
            }
        }
        fn send_message_4(
            &self,
            bss: &'params BSS,
            kck: &[u8; 16],
            supplicant_nonce: &[u8; 32],
            key_replay_counter: u64,
        ) -> impl Future<Output = Result<(), StaError>> {
            Self::send_eapol_key_frame(
                self.sta_tx_rx,
                bss.bssid,
                self.connection_parameters.own_address,
                EapolKeyFrame {
                    key_information: KeyInformation::new()
                        .with_is_pairwise(true)
                        .with_key_mic(true)
                        .with_secure(true)
                        .with_key_descriptor_version(KeyDescriptorVersion::AesHmacSha1),
                    key_length: 16,
                    key_replay_counter,
                    key_nonce: *supplicant_nonce,
                    key_mic: [0x00u8; WPA2_PSK_AKM.key_mic_len().unwrap()].as_slice(),
                    key_data: element_chain! {},
                    ..Default::default()
                },
                Some(kck),
                None,
            )
        }
        pub(super) async fn do_4whs(
            &self,
            pmk: [u8; PMK_LENGTH],
            router_operation: &mut StaRxRouterScopedOperation<'foa, 'vif, 'params>,
            bss: &'params BSS,
        ) -> Result<SecurityAssociations, StaError> {
            use esp_hal::rng::Rng;

            router_operation.transition(
            StaRxRouterOperation::CryptoHandshake{
                own_address: self.connection_parameters.own_address
            })
            .expect("This should not fail, since all three connecting operations have the same compatibility and there is no await point in the transition.");

            let mut supplicant_nonce = [0u8; 32];
            Rng::new().read(&mut supplicant_nonce);
            debug!(
                "Starting 4WHS. PMK: {}; SNonce: {}",
                HexWrapper(&pmk),
                HexWrapper(&supplicant_nonce)
            );
            let mut key_replay_counter = 0;

            let authenticator_nonce =
                Self::process_message_1(router_operation, &mut key_replay_counter).await;
            debug!(
                "Processed 4WHS message 1. ANonce: {}",
                HexWrapper(&authenticator_nonce)
            );

            let mut ptk = TransientKeySecurityAssociation::new([0u8; PTK_LENGTH], 0);
            derive_ptk(
                &pmk,
                &bss.bssid,
                &self.connection_parameters.own_address,
                &authenticator_nonce,
                &supplicant_nonce,
                &mut ptk.key,
            );
            let (kck, kek, tk) = partition_ptk(
                &ptk.key,
                WPA2_PSK_AKM,
                IEEE80211CipherSuiteSelector::Ccmp128,
            )
            .unwrap();
            let (kck, kek): ([u8; 16], [u8; 16]) =
                (kck.try_into().unwrap(), kek.try_into().unwrap());
            debug!(
                "Derived PTK. KCK: {} KEK: {}, TK: {}",
                HexWrapper(&kck),
                HexWrapper(&kek),
                HexWrapper(tk)
            );
            self.send_message_2(bss, &kck, &supplicant_nonce, key_replay_counter)
                .await?;
            debug!("Sent 4WHS message 2.");

            // We abuse a TX buffer as a general purpose buffer here.
            let scratch_buffer = self.sta_tx_rx.tx_endpoint.alloc_tx_buf().await;

            let gtk = Self::process_message_3(
                router_operation,
                scratch_buffer,
                &kck,
                &kek,
                &mut key_replay_counter,
            )
            .await;
            debug!(
                "Processed 4WHS message 3. GTK: {} GTK Key ID: {}",
                HexWrapper(&gtk.key),
                gtk.key_id
            );

            self.send_message_4(bss, &kck, &supplicant_nonce, key_replay_counter)
                .await?;
            debug!("Sent 4WHS message 4.");

            Ok(SecurityAssociations {
                ptksa: ptk,
                gtksa: gtk,
                akm_suite: WPA2_PSK_AKM,
                cipher_suite: IEEE80211CipherSuiteSelector::Ccmp128,
            })
        }
    }
}
impl<'foa, 'vif, 'params> ConnectionOperation<'foa, 'vif, 'params> {
    fn complete(self) {
        mem::forget(self);
    }
    /// Send the specified frame and wait for a response.
    ///
    /// If no response is received in the specified timeout duration, or a transmission error
    /// occurs, the step will be retried as many times as specified. This compensates for a weird
    /// behavior of some APs, where they ACK a frame, but don't transmit a response. While this is
    /// rare, it can still occur, so this significantly stabilizes connection establishment.
    async fn do_bidirectional_connection_step(
        &self,
        router_operation: &StaRxRouterScopedOperation<'foa, 'vif, 'params>,
        mut frame: TxBuffer<'foa>,
        frame_length: usize,
    ) -> Result<ReceivedFrame<'_>, StaError> {
        for _ in 0..=self.connection_parameters.config.handshake_retries {
            let Some(res) = self
                .sta_tx_rx
                .tx_endpoint
                .transmit_edca(
                    EdcaAccessCategory::default(),
                    frame,
                    frame_length,
                    TxPlcpParameters {
                        rate: self.sta_tx_rx.phy_rate(),
                        ..Default::default()
                    },
                    TxMacParameters {
                        override_seq_num: true,
                        wait_for_ack: true,
                        ..Default::default()
                    },
                    foa::RetryBehaviour::RetryUntil(7),
                )
                .wait_for_completion()
                .await
            else {
                warn!("Somehow the queue overran this shouldn't be possible.");
                break;
            };
            frame = res.frame;
            // Due to the user operation being set to authenticating, we'll only receive authentication
            // frames.
            if let Ok(frame) = router_operation
                .receive()
                .with_timeout(self.connection_parameters.config.handshake_timeout)
                .await
            {
                return Ok(frame);
            } else {
                trace!("Response to bidirectional connection step timed out.");
                continue;
            };
        }
        Err(StaError::ResponseTimeout)
    }
    /// Authenticate with the BSS.
    ///
    /// This currently only performs open system authentication.
    async fn do_auth(
        &self,
        router_operation: &StaRxRouterScopedOperation<'foa, 'vif, 'params>,
        bss: &BSS,
    ) -> Result<(), StaError> {
        let auth_frame = AuthenticationFrame {
            header: ManagementFrameHeader {
                receiver_address: bss.bssid,
                bssid: bss.bssid,
                transmitter_address: self.connection_parameters.own_address,
                sequence_control: SequenceControl::new(),
                duration: 0,
                ..Default::default()
            },
            body: AuthenticationBody {
                status_code: IEEE80211StatusCode::Success,
                authentication_algorithm_number: IEEE80211AuthenticationAlgorithmNumber::OpenSystem,
                authentication_transaction_sequence_number: 1,
                elements: element_chain! {},
                _phantom: PhantomData,
            },
        };
        // Allocate a TX buffer and serialize the frame.
        let mut tx_buffer = self.sta_tx_rx.tx_endpoint.alloc_tx_buf().await;
        let written = tx_buffer.pwrite(auth_frame, 0).unwrap();
        // Transmit an authentication frame and wait for the response.
        let response = self
            .do_bidirectional_connection_step(router_operation, tx_buffer, written)
            .await?;
        // Try to parse the frame or return an error.
        let Ok(auth_frame) = response.mpdu_buffer().pread::<AuthenticationFrame>(0) else {
            debug!(
                "Failed to authenticate with {}, frame deserialization failed.",
                bss.bssid
            );
            return Err(StaError::FrameDeserializationFailed);
        };
        // Check if the authentication was successful and return an authentication failure if not.
        if auth_frame.status_code == IEEE80211StatusCode::Success {
            debug!("Successfully authenticated with {}.", bss.bssid);
            Ok(())
        } else {
            debug!(
                "Failed to authenticate with {}, status: {:?}.",
                bss.bssid, auth_frame.status_code
            );
            Err(StaError::AuthenticationFailure(auth_frame.status_code))
        }
    }
    /// Associate with the BSS.
    ///
    /// Like authentication, this only performs the bare minimum with a set of predetermined
    /// supported rates.
    async fn do_assoc(
        &self,
        router_operation: &mut StaRxRouterScopedOperation<'foa, 'vif, 'params>,
        bss: &BSS,
    ) -> Result<AssociationID, StaError> {
        router_operation.transition(
            StaRxRouterOperation::Associating {
                own_address: self.connection_parameters.own_address
            })
            .expect("This should not fail, since all three connecting operations have the same compatibility and there is no await point in the transition.");

        let rsn_active = bss.security_config != SecurityConfig::Open;
        let mut tx_buffer = self.sta_tx_rx.tx_endpoint.alloc_tx_buf().await;
        let mut assoc_request_frame = AssociationRequestFrame {
            header: ManagementFrameHeader {
                receiver_address: bss.bssid,
                bssid: bss.bssid,
                transmitter_address: self.connection_parameters.own_address,
                sequence_control: SequenceControl::new(),
                duration: 60,
                ..Default::default()
            },
            body: AssociationRequestBody {
                capabilities_info: CapabilitiesInformation::new()
                    .with_is_ess(true)
                    .with_is_confidentiality_required(rsn_active),
                listen_interval: 0,
                elements: element_chain! {
                    SSIDElement::new(bss.ssid.as_str()).ok_or(StaError::InvalidBss)?,
                    DEFAULT_SUPPORTED_RATES,
                    DEFAULT_XRATES
                },
                _phantom: PhantomData,
            },
        }
        .into_dynamic(tx_buffer.as_mut())
        .unwrap();

        if rsn_active {
            assoc_request_frame
                .add_element(RsnElement::WPA2_PERSONAL)
                .unwrap();
        }

        let written = assoc_request_frame.finish(false).unwrap();
        // Transmit an association request and wait for the association response.
        let response = self
            .do_bidirectional_connection_step(router_operation, tx_buffer, written)
            .await?;
        // Try to parse the response or return an error.
        let Ok(assoc_response) = response.mpdu_buffer().pread::<AssociationResponseFrame>(0) else {
            debug!(
                "Failed to associate with {}, frame deserialization failed.",
                bss.bssid
            );
            return Err(StaError::FrameDeserializationFailed);
        };
        if let Some(aid) = assoc_response.association_id
            && assoc_response.status_code == IEEE80211StatusCode::Success
        {
            debug!(
                "Successfully associated with {}, AID: {:?}.",
                bss.bssid, aid
            );
            return Ok(aid);
        }
        debug!(
            "Failed to associate with {}, status: {:?}.",
            bss.bssid, assoc_response.status_code
        );
        debug!("Assoc frame: {}", HexWrapper(response.mpdu_buffer()));
        Err(StaError::AssociationFailure(assoc_response.status_code))
    }
    fn configure_rx_filters(&self, bss: &BSS) {
        // Here we set and enable the BSSID and RA filters. Group-addressed
        // frames (e.g. DHCP replies) do not match the unicast RA filter, so
        // multicast blocking must stay disabled while BSSID filtering remains.
        self.sta_tx_rx
            .interface_control
            .set_filtered_address_types(true, false);
        self.sta_tx_rx.interface_control.set_filter(
            RxFilterBank::ReceiverAddress,
            *self.connection_parameters.own_address,
        );
        self.sta_tx_rx
            .interface_control
            .set_filter(RxFilterBank::Bssid, *bss.bssid);
    }
    async fn run(
        self,
        rx_router_endpoint: &'params mut StaRxRouterEndpoint<'foa, 'vif>,
        bss: &BSS,
    ) -> Result<AssociationID, StaError> {
        debug!(
            "Connecting to {} on channel {} with MAC address {}.",
            bss.bssid, bss.channel, self.connection_parameters.own_address
        );
        // Start the bringup operation for LMAC channel lock.
        let bringup_operation = self
            .sta_tx_rx
            .interface_control
            .begin_interface_bringup_operation(bss.channel)
            .map_err(StaError::LMacError)?;

        // Start the RX router operation, so that authentication and association frames are routed
        // to us for the duration of the connection bringup.
        // NOTE: If further protocol negotiations, like RSN, TDLS, FT etc. are added in the future,
        // the match statement in the RX router will have to be expanded, to route those frames
        // too.
        let (mut router_operation, _) = join(
            rx_router_endpoint.start_operation(StaRxRouterOperation::Authenticating {
                own_address: self.connection_parameters.own_address,
            }),
            self.sta_tx_rx
                .interface_control
                .wait_for_off_channel_completion(),
        )
        .await;

        #[cfg(feature = "rsn")]
        let pmk_and_key_slots = if bss.security_config != SecurityConfig::Open
            && let Some(credentials) = self.connection_parameters.credentials
        {
            let [gtk_key_slot, ptk_key_slot] = core::array::from_fn(|_| {
                self.sta_tx_rx
                    .interface_control
                    .acquire_key_slot()
                    .ok_or(StaError::NoKeySlotsAvailable)
            });
            let mut pmk = [0u8; crate::rsn::PMK_LENGTH];
            if credentials.pmk(&mut pmk, bss.ssid.as_str()).is_err() {
                debug!("Invalid PSK length.");
                return Err(StaError::InvalidPskLength);
            }
            Some((pmk, gtk_key_slot?, ptk_key_slot?))
        } else {
            None
        };

        // Configure the RX filters to the specified addresses, so that we actually receive frames
        // from the AP.
        self.configure_rx_filters(bss);

        // Try to authenticate with the AP.
        self.do_auth(&router_operation, bss).await?;

        // Try to associate with the AP.
        let aid = self.do_assoc(&mut router_operation, bss).await?;

        #[cfg(feature = "rsn")]
        if let Some((pmk, gtk_key_slot, ptk_key_slot)) = pmk_and_key_slots {
            let crypto_keys = self.do_4whs(pmk, &mut router_operation, bss).await?;
            self.sta_tx_rx.crypto_state.lock(|rc| {
                let _ = rc.borrow_mut().insert(crate::rsn::CryptoState::new(
                    gtk_key_slot,
                    ptk_key_slot,
                    *bss.bssid,
                    crypto_keys,
                ));
            })
        }

        // By marking the connection operation as completed, we forget self and therefore the drop
        // code never gets executed and the filter configuration remains in place.
        self.complete();
        router_operation.complete();
        bringup_operation.complete();

        Ok(aid)
    }
}
impl Drop for ConnectionOperation<'_, '_, '_> {
    fn drop(&mut self) {
        self.sta_tx_rx
            .interface_control
            .clear_filter(RxFilterBank::ReceiverAddress);
        self.sta_tx_rx
            .interface_control
            .clear_filter(RxFilterBank::Bssid);
    }
}
pub fn connect<'foa, 'vif, 'params>(
    sta_tx_rx: &'params StaTxRx<'foa, 'vif>,
    rx_router_endpoint: &'params mut StaRxRouterEndpoint<'foa, 'vif>,
    bss: &'params BSS,
    connection_parameters: &'params ConnectionParameters<'params>,
) -> impl Future<Output = Result<AssociationID, StaError>> {
    ConnectionOperation {
        sta_tx_rx,
        connection_parameters,
    }
    .run(rx_router_endpoint, bss)
}
