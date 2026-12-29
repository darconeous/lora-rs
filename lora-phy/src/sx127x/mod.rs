mod radio_kind_params;
mod sx1272;
pub use sx1272::Sx1272;
mod sx1276;
pub use sx1276::Sx1276;

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::*;
use radio_kind_params::*;

use crate::mod_params::*;
use crate::mod_traits::IrqState;
use crate::{InterfaceVariant, RadioKind, SpiInterface};

// TCXO flag
const TCXO_FOR_OSCILLATOR: u8 = 0x10u8;

// Limits for preamble detection window in single reception mode
const SX127X_MIN_LORA_SYMB_NUM_TIMEOUT: u16 = 4;
const SX127X_MAX_LORA_SYMB_NUM_TIMEOUT: u16 = 1023;

// Constant values need to compute the RSSI value
const SX1272_RSSI_OFFSET: i16 = -139;
const SX1276_RSSI_OFFSET_LF: i16 = -164;
const SX1276_RSSI_OFFSET_HF: i16 = -157;
const SX1276_RF_MID_BAND_THRESH: u32 = 525_000_000;

// Frequency synthesizer step: FXOSC (32 MHz) / 2^19. Computed exactly in
// u64 with rounding — shortcut formulas that are only exact for whole and
// half MHz values put fractional frequencies (e.g. 910.525 MHz) up to half
// a step-quantum times 2^SCALE (~9.4 kHz) off, a significant fraction of
// the receiver's ±BW/4 offset tolerance at narrow bandwidths.
const FXOSC_HZ: u64 = 32_000_000;

fn freq_to_pll_step(freq_in_hz: u32) -> u32 {
    ((freq_in_hz as u64 * (1 << 19) + FXOSC_HZ / 2) / FXOSC_HZ) as u32
}

fn pll_step_to_freq(pll_step: u32) -> u32 {
    ((pll_step as u64 * FXOSC_HZ + (1 << 18)) >> 19) as u32
}

// RSSI requires linearization when SNR >= 0
// Section 3.5.5 - Note 3
fn linearize_rssi(rssi: u8) -> i16 {
    // Integer approximation for RSSI * 16.0 / 15.0
    // General formula for integer division with rounding:
    // x / d == floor((x + floor(d / 2)) / d), when d > 0
    const DIVISOR: i16 = 15;
    (rssi as i16 * 16 + (DIVISOR / 2)) / DIVISOR
}

// Packet RSSI from RegPktRssiValue, corrected by the packet SNR below 0 dB
// (datasheet: Packet RSSI = offset + PacketRssi + PacketSnr * 0.25)
fn packet_rssi(rssi_offset: i16, packet_rssi: u8, snr_quarter_db: i16) -> i16 {
    if snr_quarter_db >= 0 {
        rssi_offset + linearize_rssi(packet_rssi)
    } else {
        rssi_offset + packet_rssi as i16 + quarter_db_to_db(snr_quarter_db)
    }
}

/// Configuration for SX127x-based boards
pub struct Config<C: Sx127xVariant> {
    /// LoRa chip used on specific board
    pub chip: C,
    /// Whether board is using crystal oscillator or external clock
    pub tcxo_used: bool,
    /// Whether to use PA_BOOST for transmit instead of RFO (sx1272) or RFO_LF (sx1276).
    /// NB! Depends on board layout.
    pub tx_boost: bool,
    /// Whether to boost receive
    pub rx_boost: bool,
}

/// Base for the RadioKind implementation for the LoRa chip kind and board type
pub struct Sx127x<SPI, IV, C: Sx127xVariant + Sized> {
    intf: SpiInterface<SPI, IV>,
    config: Config<C>,
    data: C::Data,
}

impl<SPI, IV, C> Sx127x<SPI, IV, C>
where
    SPI: SpiDevice<u8>,
    IV: InterfaceVariant,
    C: Sx127xVariant,
{
    /// Create an instance of the RadioKind implementation for the LoRa chip kind and board type
    pub fn new(spi: SPI, iv: IV, config: Config<C>) -> Self {
        let intf = SpiInterface::new(spi, iv);
        Self {
            intf,
            config,
            data: Default::default(),
        }
    }

    /// Set [`Config::rx_boost`], from the next receive or channel activity
    /// detection on. Nothing is sent to the radio before then.
    pub fn set_rx_boost(&mut self, on: bool) {
        self.config.rx_boost = on;
    }

    // Utility functions
    async fn write_register(&mut self, register: Register, value: u8) -> Result<(), RadioError> {
        let write_buffer = [register.write_addr(), value];
        self.intf.write(&write_buffer, false).await
    }

    async fn read_register(&mut self, register: Register) -> Result<u8, RadioError> {
        let write_buffer = [register.read_addr()];
        let mut read_buffer = [0x00u8];
        self.intf.read(&write_buffer, &mut read_buffer).await?;
        Ok(read_buffer[0])
    }

    async fn read_buffer(&mut self, register: Register, buf: &mut [u8]) -> Result<(), RadioError> {
        self.intf.read(&[register.read_addr()], buf).await
    }

    async fn write_buffer(&mut self, register: Register, buf: &[u8]) -> Result<(), RadioError> {
        self.intf.write_with_payload(&[register.write_addr()], buf, false).await
    }

    // Set the number of symbols the radio will wait to detect a reception (up to 1023 symbols)
    async fn set_lora_symbol_num_timeout(&mut self, symbol_num: u16) -> Result<(), RadioError> {
        let val = symbol_num.min(SX127X_MAX_LORA_SYMB_NUM_TIMEOUT);

        let symbol_num_msb = ((val >> 8) & 0x03) as u8;
        let symbol_num_lsb = (val & 0xff) as u8;
        let mut config_2 = self.read_register(Register::RegModemConfig2).await?;
        config_2 = (config_2 & 0xfcu8) | symbol_num_msb;
        self.write_register(Register::RegModemConfig2, config_2).await?;
        self.write_register(Register::RegSymbTimeoutLsb, symbol_num_lsb).await
    }

    // Set the over current protection (mA) on the radio
    async fn set_ocp(&mut self, ocp_trim: OcpTrim) -> Result<(), RadioError> {
        self.write_register(Register::RegOcp, ocp_trim.value()).await
    }

    /// Read a raw register by address — bring-up/diagnostic use only.
    pub async fn read_register_raw(&mut self, addr: u8) -> Result<u8, RadioError> {
        let mut read_buffer = [0x00u8];
        self.intf.read(&[addr & 0x7f], &mut read_buffer).await?;
        Ok(read_buffer[0])
    }

    async fn write_register_raw(&mut self, addr: u8, value: u8) -> Result<(), RadioError> {
        let write_buffer = [addr | 0x80, value];
        self.intf.write(&write_buffer, false).await
    }
}

impl<SPI, IV, C> RadioKind for Sx127x<SPI, IV, C>
where
    SPI: SpiDevice<u8>,
    IV: InterfaceVariant,
    C: Sx127xVariant,
{
    async fn init_lora(&mut self, sync_word: u8) -> Result<(), RadioError> {
        if self.config.tcxo_used {
            self.write_register(C::reg_txco(), TCXO_FOR_OSCILLATOR).await?;
        }

        self.write_register(Register::RegSyncWord, sync_word).await?;

        self.set_tx_rx_buffer_base_address(0, 0).await?;

        C::init_lora(self, sync_word).await?;

        Ok(())
    }

    fn create_modulation_params(
        &self,
        spreading_factor: SpreadingFactor,
        bandwidth: Bandwidth,
        coding_rate: CodingRate,
        frequency_in_hz: u32,
    ) -> Result<ModulationParams, RadioError> {
        // Parameter validation
        spreading_factor_value(spreading_factor)?;
        coding_rate_value(coding_rate)?;
        C::bandwidth_value(bandwidth)?;
        if ((bandwidth == Bandwidth::_250KHz) || (bandwidth == Bandwidth::_500KHz)) && (frequency_in_hz < 400_000_000) {
            return Err(RadioError::InvalidBandwidthForFrequency);
        }

        // Section 4.1.1.5 and 4.1.1.6
        let bw_in_hz = u32::from(bandwidth);
        let symbol_duration = 1000 / (bw_in_hz / (0x01u32 << spreading_factor_value(spreading_factor)?));
        let mut low_data_rate_optimize = 0x00u8;
        if symbol_duration > 16 {
            low_data_rate_optimize = 0x01u8
        }

        Ok(ModulationParams {
            spreading_factor,
            bandwidth,
            coding_rate,
            low_data_rate_optimize,
            frequency_in_hz,
        })
    }

    fn create_packet_params(
        &self,
        preamble_length: u16,
        implicit_header: bool,
        payload_length: u8,
        crc_on: bool,
        iq_inverted: bool,
        modulation_params: &ModulationParams,
    ) -> Result<PacketParams, RadioError> {
        // Parameter validation
        if (modulation_params.spreading_factor == SpreadingFactor::_6) && !implicit_header {
            return Err(RadioError::InvalidSF6ExplicitHeaderRequest);
        }

        Ok(PacketParams {
            preamble_length,
            implicit_header,
            payload_length,
            crc_on,
            iq_inverted,
        })
    }

    async fn reset(&mut self, delay: &mut impl DelayNs) -> Result<(), RadioError> {
        self.intf.iv.reset(delay).await?;
        self.set_sleep(false, delay).await?; // ensure sleep mode is entered so that the LoRa mode bit is set
        Ok(())
    }

    async fn ensure_ready(&mut self, _mode: RadioMode) -> Result<(), RadioError> {
        Ok(())
    }

    async fn set_standby(&mut self) -> Result<(), RadioError> {
        self.write_register(Register::RegOpMode, LoRaMode::Standby.value())
            .await?;
        self.intf.iv.disable_rf_switch().await
    }

    async fn set_sleep(&mut self, _warm_start_if_possible: bool, _delay: &mut impl DelayNs) -> Result<(), RadioError> {
        // Warm start is unavailable for sx127x
        self.intf.iv.disable_rf_switch().await?;
        let buf = [Register::RegOpMode.write_addr(), LoRaMode::Sleep.value()];
        // NB! Switching to sleep mode is "sleep" command...
        self.intf.write(&buf, true).await?;

        Ok(())
    }

    async fn set_tx_rx_buffer_base_address(
        &mut self,
        tx_base_addr: usize,
        rx_base_addr: usize,
    ) -> Result<(), RadioError> {
        if tx_base_addr > 255 || rx_base_addr > 255 {
            return Err(RadioError::InvalidBaseAddress(tx_base_addr, rx_base_addr));
        }
        self.write_register(Register::RegFifoTxBaseAddr, tx_base_addr as u8)
            .await?;
        self.write_register(Register::RegFifoRxBaseAddr, rx_base_addr as u8)
            .await
    }

    // Set parameters associated with power for a send operation.
    //   p_out                   desired RF output power (dBm)
    //   mdltn_params            needed for a power vs channel frequency validation
    //   is_tx_prep              indicates which ramp up time to use
    async fn set_tx_power_and_ramp_time(
        &mut self,
        p_out: i32,
        _mdltn_params: Option<&ModulationParams>,
        is_tx_prep: bool,
    ) -> Result<(), RadioError> {
        debug!("tx power = {}", p_out);

        // Configure tx power and boost
        C::set_tx_power(self, p_out, self.config.tx_boost).await?;

        let ramp_time = match is_tx_prep {
            true => RampTime::Ramp40Us,   // for instance, prior to TX or CAD
            false => RampTime::Ramp250Us, // for instance, on initialization
        };

        let val = C::ramp_value(ramp_time);
        self.write_register(Register::RegPaRamp, val).await
    }

    async fn set_modulation_params(&mut self, mdltn_params: &ModulationParams) -> Result<(), RadioError> {
        let sf_val = spreading_factor_value(mdltn_params.spreading_factor)?;
        let bw_val = C::bandwidth_value(mdltn_params.bandwidth)?;
        let coding_rate_denominator_val = coding_rate_denominator_value(mdltn_params.coding_rate)?;
        debug!(
            "sf = {}, bw = {}, cr_denom = {}",
            sf_val, bw_val, coding_rate_denominator_val
        );
        // Configure LoRa optimization (0x31) and detection threshold registers (0x37)
        let (opt, thr) = match mdltn_params.spreading_factor {
            SpreadingFactor::_6 => (0x05, 0x0c),
            _ => (0x03, 0x0a),
        };
        let reg_val = self.read_register(Register::RegDetectionOptimize).await?;
        // Keep reserved bits [6:3] for RegDetectOptimize
        let val = (reg_val & 0b0111_1000) | opt;
        self.write_register(Register::RegDetectionOptimize, val).await?;
        self.write_register(Register::RegDetectionThreshold, thr).await?;
        // Spreading Factor, Bandwidth, codingrate, ldro

        C::set_modulation_params(self, mdltn_params).await?;

        Ok(())
    }

    async fn set_packet_params(&mut self, pkt_params: &PacketParams) -> Result<(), RadioError> {
        self.write_register(
            Register::RegPreambleMsb,
            ((pkt_params.preamble_length >> 8) & 0x00ff) as u8,
        )
        .await?;
        self.write_register(Register::RegPreambleLsb, (pkt_params.preamble_length & 0x00ff) as u8)
            .await?;

        C::set_packet_params(self, pkt_params).await?;

        if pkt_params.implicit_header {
            // Set the expected packet receive size, which is only applicable for implicit header mode
            self.write_register(Register::RegPayloadLength, pkt_params.payload_length)
                .await?;
        }

        // IQ inversion:
        // RegInvertiq - [0x33]
        // [6] - InvertIQRX
        // [5:1] - Reserved: 0x13
        // [0] - InvertIQTX
        // RegInvertiq2 - [0x3b]
        // Set to 0x19 when RX, otherwise set 0x1d
        let (iq1, iq2) = match pkt_params.iq_inverted {
            true => (1 << 6, 0x19),
            false => (1 << 0, 0x1d),
        };
        // Keep reserved value for InvertIq as well
        self.write_register(Register::RegInvertiq, (0x13 << 1) | iq1).await?;
        self.write_register(Register::RegInvertiq2, iq2).await?;
        Ok(())
    }

    // Calibrate the receiver chain (image rejection + wideband RSSI) at
    // the operating frequency — Semtech reference driver's
    // `RxChainCalibration`. The POR auto-calibration runs at the 434 MHz
    // LF-band default; HF-band operation without a recalibration degrades
    // image rejection, raising the effective noise floor. RegImageCal
    // (0x3B) exists only on the FSK register page, so the chip is
    // temporarily switched to FSK mode (LongRangeMode is only writable in
    // sleep) and restored to LoRa standby afterwards.
    async fn calibrate_image(&mut self, frequency_in_hz: u32) -> Result<(), RadioError> {
        const REG_OP_MODE: u8 = 0x01;
        const REG_FRF_MSB: u8 = 0x06;
        const REG_PA_CONFIG: u8 = 0x09;
        const REG_IMAGE_CAL: u8 = 0x3b; // FSK page
        const IMAGE_CAL_START: u8 = 0x40;
        const IMAGE_CAL_RUNNING: u8 = 0x20;

        // Cut the PA during calibration (reference-driver precaution).
        let pa_config = self.read_register_raw(REG_PA_CONFIG).await?;
        self.write_register_raw(REG_PA_CONFIG, 0x00).await?;

        // LoRa standby → LoRa sleep (LongRangeMode is only writable in
        // sleep) → FSK sleep → FSK standby.
        self.write_register_raw(REG_OP_MODE, LoRaMode::Sleep.value()).await?;
        self.write_register_raw(REG_OP_MODE, 0x00).await?;
        self.write_register_raw(REG_OP_MODE, 0x01).await?;

        // Tune to the operating frequency, then run the calibration.
        let frf = freq_to_pll_step(frequency_in_hz);
        self.write_register_raw(REG_FRF_MSB, (frf >> 16) as u8).await?;
        self.write_register_raw(REG_FRF_MSB + 1, (frf >> 8) as u8).await?;
        self.write_register_raw(REG_FRF_MSB + 2, frf as u8).await?;

        let cal = self.read_register_raw(REG_IMAGE_CAL).await?;
        self.write_register_raw(REG_IMAGE_CAL, cal | IMAGE_CAL_START).await?;
        // Datasheet: calibration completes in ~10 ms; each SPI poll is
        // microseconds, so bound the wait generously instead of hanging
        // forever on a wedged chip.
        let mut spins: u32 = 0;
        while self.read_register_raw(REG_IMAGE_CAL).await? & IMAGE_CAL_RUNNING != 0 {
            spins += 1;
            if spins > 100_000 {
                break;
            }
        }

        // FSK sleep → LoRa sleep → LoRa standby; restore the PA config.
        self.write_register_raw(REG_OP_MODE, 0x00).await?;
        self.write_register_raw(REG_OP_MODE, LoRaMode::Sleep.value()).await?;
        self.write_register_raw(REG_OP_MODE, LoRaMode::Standby.value()).await?;
        self.write_register_raw(REG_PA_CONFIG, pa_config).await?;
        Ok(())
    }

    async fn set_channel(&mut self, frequency_in_hz: u32) -> Result<(), RadioError> {
        debug!("channel = {}", frequency_in_hz);
        let frf = freq_to_pll_step(frequency_in_hz);
        self.write_register(Register::RegFrfMsb, ((frf & 0x00FF0000) >> 16) as u8)
            .await?;
        self.write_register(Register::RegFrfMid, ((frf & 0x0000FF00) >> 8) as u8)
            .await?;
        self.write_register(Register::RegFrfLsb, (frf & 0x000000FF) as u8).await
    }

    async fn set_payload(&mut self, payload: &[u8]) -> Result<(), RadioError> {
        self.write_register(Register::RegFifoAddrPtr, 0x00u8).await?;
        self.write_register(Register::RegPayloadLength, 0x00u8).await?;
        self.write_buffer(Register::RegFifo, payload).await?;
        self.write_register(Register::RegPayloadLength, payload.len() as u8)
            .await
    }

    async fn do_tx(&mut self) -> Result<(), RadioError> {
        self.intf.iv.enable_rf_switch_tx().await?;

        self.write_register(Register::RegOpMode, LoRaMode::Tx.value()).await
    }

    async fn do_rx(&mut self, rx_mode: RxMode) -> Result<(), RadioError> {
        let (num_symbols, mode) = match rx_mode {
            RxMode::DutyCycle(_) => Err(RadioError::DutyCycleUnsupported),
            RxMode::Single(ns) => Ok((ns.max(SX127X_MIN_LORA_SYMB_NUM_TIMEOUT), LoRaMode::RxSingle)),
            RxMode::Continuous => Ok((0, LoRaMode::RxContinuous)),
        }?;

        self.intf.iv.enable_rf_switch_rx().await?;

        self.set_lora_symbol_num_timeout(num_symbols).await?;

        let lna_gain = if self.config.rx_boost {
            LnaGain::G1.boosted_value()
        } else {
            LnaGain::G1.value()
        };
        self.write_register(Register::RegLna, lna_gain).await?;

        self.write_register(Register::RegFifoAddrPtr, 0x00u8).await?;

        self.write_register(Register::RegOpMode, mode.value()).await
    }

    async fn get_rx_payload(
        &mut self,
        rx_pkt_params: &PacketParams,
        receiving_buffer: &mut [u8],
    ) -> Result<u8, RadioError> {
        let payload_length = if rx_pkt_params.implicit_header {
            rx_pkt_params.payload_length
        } else {
            self.read_register(Register::RegRxNbBytes).await?
        };
        if (payload_length as usize) > receiving_buffer.len() {
            return Err(RadioError::PayloadSizeMismatch(
                payload_length as usize,
                receiving_buffer.len(),
            ));
        }
        let fifo_addr = self.read_register(Register::RegFifoRxCurrentAddr).await?;
        self.write_register(Register::RegFifoAddrPtr, fifo_addr).await?;
        self.read_buffer(Register::RegFifo, &mut receiving_buffer[0..payload_length as usize])
            .await?;
        self.write_register(Register::RegFifoAddrPtr, 0x00u8).await?;

        Ok(payload_length)
    }

    async fn get_rx_packet_status(&mut self) -> Result<PacketStatus, RadioError> {
        let snr_quarter_db = self.read_register(Register::RegPktSnrValue).await? as i8 as i16;
        let raw_rssi = self.read_register(Register::RegPktRssiValue).await?;
        let rssi_offset = C::rssi_offset(self).await?;

        Ok(PacketStatus {
            rssi: packet_rssi(rssi_offset, raw_rssi, snr_quarter_db),
            snr: quarter_db_to_db(snr_quarter_db),
            snr_quarter_db,
            signal_rssi: None,
        })
    }

    async fn get_rssi(&mut self) -> Result<i16, RadioError> {
        let rssi_value = self.read_register(Register::RegRssiValue).await?;
        let rssi_offset = C::rssi_offset(self).await?;
        Ok(rssi_offset + rssi_value as i16)
    }

    async fn do_cad(&mut self, _mdltn_params: &ModulationParams) -> Result<(), RadioError> {
        self.intf.iv.enable_rf_switch_rx().await?;

        let mut lna_gain_final = LnaGain::G1.value();
        if self.config.rx_boost {
            lna_gain_final = LnaGain::G1.boosted_value();
        }
        self.write_register(Register::RegLna, lna_gain_final).await?;

        self.write_register(Register::RegOpMode, LoRaMode::Cad.value()).await
    }

    // Set the IRQ mask to disable unwanted interrupts,
    // enable interrupts on DIO pins (sx127x has multiple),
    // and allow interrupts.
    async fn set_irq_params(&mut self, radio_mode: Option<RadioMode>) -> Result<(), RadioError> {
        match radio_mode {
            Some(RadioMode::Transmit) => {
                self.write_register(
                    Register::RegIrqFlagsMask,
                    IrqMask::All.value() ^ IrqMask::TxDone.value(),
                )
                .await?;

                let mut dio_mapping_1 = self.read_register(Register::RegDioMapping1).await?;
                dio_mapping_1 = (dio_mapping_1 & DioMapping1Dio0::Mask.value()) | DioMapping1Dio0::TxDone.value();
                self.write_register(Register::RegDioMapping1, dio_mapping_1).await?;
            }
            Some(RadioMode::Receive(_)) => {
                self.write_register(
                    Register::RegIrqFlagsMask,
                    IrqMask::All.value()
                        ^ (IrqMask::RxDone.value()
                            | IrqMask::RxTimeout.value()
                            | IrqMask::CRCError.value()
                            | IrqMask::HeaderValid.value()),
                )
                .await?;

                // HeaderValid and CRCError are mutually exclusive when attempting to
                // trigger DIO-based interrupt, so our approach is to trigger HeaderValid
                // as this is required for preamble detection.
                let dio_mapping_1 = self.read_register(Register::RegDioMapping1).await?;
                let val = (dio_mapping_1
                    & DioMapping1Dio0::Mask.value()
                    & DioMapping1Dio1::Mask.value()
                    & DioMapping1Dio3::Mask.value())
                    | (DioMapping1Dio0::RxDone.value()
                        | DioMapping1Dio1::RxTimeOut.value()
                        | DioMapping1Dio3::ValidHeader.value());
                self.write_register(Register::RegDioMapping1, val).await?;
            }
            Some(RadioMode::ChannelActivityDetection) => {
                self.write_register(
                    Register::RegIrqFlagsMask,
                    IrqMask::All.value() ^ (IrqMask::CADDone.value() | IrqMask::CADActivityDetected.value()),
                )
                .await?;

                let mut dio_mapping_1 = self.read_register(Register::RegDioMapping1).await?;
                dio_mapping_1 = (dio_mapping_1 & DioMapping1Dio0::Mask.value()) | DioMapping1Dio0::CadDone.value();
                self.write_register(Register::RegDioMapping1, dio_mapping_1).await?;
            }
            _ => {
                self.write_register(Register::RegIrqFlagsMask, IrqMask::All.value())
                    .await?;

                let mut dio_mapping_1 = self.read_register(Register::RegDioMapping1).await?;
                dio_mapping_1 = (dio_mapping_1 & DioMapping1Dio0::Mask.value()) | DioMapping1Dio0::Other.value();
                self.write_register(Register::RegDioMapping1, dio_mapping_1).await?;
            }
        }

        // clear all active IRQ flags
        self.write_register(Register::RegIrqFlags, 0xffu8).await?;

        Ok(())
    }

    async fn await_irq(&mut self) -> Result<(), RadioError> {
        self.intf.iv.await_irq().await
    }

    async fn get_irq_state(
        &mut self,
        radio_mode: RadioMode,
        cad_activity_detected: Option<&mut bool>,
    ) -> Result<Option<IrqState>, RadioError> {
        let irq_flags = self.read_register(Register::RegIrqFlags).await?;
        match radio_mode {
            RadioMode::Transmit => {
                if (irq_flags & IrqMask::TxDone.value()) == IrqMask::TxDone.value() {
                    debug!("TxDone in radio mode {}", radio_mode);
                    return Ok(Some(IrqState::Done));
                }
            }
            RadioMode::Receive(RxMode::Continuous) | RadioMode::Receive(RxMode::Single(_)) => {
                // CRCError before RxDone: a packet whose payload CRC failed
                // raises *both*, and its bytes are still sitting in the FIFO.
                // Reporting Done for it hands the caller a corrupt frame that
                // looks received, with nothing in PacketStatus to tell the
                // difference.
                if IrqMask::CRCError.is_set_in(irq_flags) {
                    debug!("CRCError in radio mode {}", radio_mode);
                    return Err(RadioError::CrcError);
                }
                if (irq_flags & IrqMask::RxDone.value()) == IrqMask::RxDone.value() {
                    debug!("RxDone in radio mode {}", radio_mode);
                    return Ok(Some(IrqState::Done));
                }
                if (irq_flags & IrqMask::RxTimeout.value()) == IrqMask::RxTimeout.value() {
                    debug!("RxTimeout in radio mode {}", radio_mode);
                    return Err(RadioError::ReceiveTimeout);
                }
                if IrqMask::HeaderValid.is_set_in(irq_flags) {
                    debug!("HeaderValid in radio mode {}", radio_mode);
                    return Ok(Some(IrqState::PreambleReceived));
                }
            }
            RadioMode::ChannelActivityDetection => {
                if (irq_flags & IrqMask::CADDone.value()) == IrqMask::CADDone.value() {
                    debug!("CADDone in radio mode {}", radio_mode);
                    // TODO: don't like how we mutate the cad_activity_detected parameter
                    if let Some(cad_activity_detected) = cad_activity_detected {
                        // Check if the CAD (Channel Activity Detection) Activity Detected flag is set in irq_flags and then update the reference
                        *(cad_activity_detected) =
                            (irq_flags & IrqMask::CADActivityDetected.value()) == IrqMask::CADActivityDetected.value();
                    }

                    return Ok(Some(IrqState::Done));
                }
            }
            RadioMode::Sleep | RadioMode::Standby | RadioMode::Listen => {
                warn!("IRQ during sleep/standby/listen?");
            }
            RadioMode::FrequencySynthesis => todo!(),
            RadioMode::Receive(RxMode::DutyCycle(_)) => todo!(),
        }

        // If no specific IRQ condition is met, return None
        Ok(None)
    }

    async fn clear_irq_status(&mut self) -> Result<(), RadioError> {
        self.write_register(Register::RegIrqFlags, 0xffu8).await // clear all interrupts
    }

    /// Process the radio IRQ. Log unexpected interrupts. Packets from other
    /// devices can cause unexpected interrupts.
    ///
    /// NB! Do not await this future in a select branch as interrupting it
    /// mid-flow could cause radio lock up.
    async fn process_irq_event(
        &mut self,
        radio_mode: RadioMode,
        cad_activity_detected: Option<&mut bool>,
        clear_interrupts: bool,
    ) -> Result<Option<IrqState>, RadioError> {
        let irq_state = self.get_irq_state(radio_mode, cad_activity_detected).await;
        if clear_interrupts {
            self.clear_irq_status().await?;
        }
        irq_state
    }

    /// Set the LoRa chip into the TxContinuousWave mode
    async fn set_tx_continuous_wave_mode(&mut self) -> Result<(), RadioError> {
        C::set_tx_continuous_wave_mode(self).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // FXOSC[32 MHz] * 1000000 (Hz/MHz) / 524288 (2^19)
    const FREQUENCY_SYNTHESIZER_STEP: f64 = 61.03515625;

    #[test]
    fn pll_step_freq_u32_vs_f64() {
        // Simplified integer calculation converges with floating
        // point formula for full and half megahertz values
        const D: u32 = 2;
        for freq in D * 137..=(D * 1020) {
            let f = freq * (1_000_000 / D);

            let pll = freq_to_pll_step(f);
            assert_eq!(pll, (f as f64 / FREQUENCY_SYNTHESIZER_STEP) as u32);
            assert_eq!(pll_step_to_freq(pll), f);
        }
    }

    #[test]
    fn pll_step_exact_for_fractional_frequencies() {
        // Fractional frequencies must be programmed to the nearest PLL
        // step (~61 Hz), not floored to a coarser grid. MeshCore US:
        // 910.525 MHz / 61.03515625 = 14918041.6 → 14918042.
        let pll = freq_to_pll_step(910_525_000);
        assert_eq!(pll, 14_918_042);
        // Round-trip error is bounded by half a synthesizer step.
        let freq = pll_step_to_freq(pll);
        assert!((freq as i64 - 910_525_000i64).abs() <= 31);
    }

    #[test]
    fn test_rssi_linearization() {
        const DELTA: f32 = 0.5;
        for offset in [SX1272_RSSI_OFFSET, SX1276_RSSI_OFFSET_LF, SX1276_RSSI_OFFSET_HF] {
            for rssi in 0..=u8::MAX {
                let float_rssi = offset as f32 + rssi as f32 * 16.0 / 15.0;
                let approx_rssi = offset + linearize_rssi(rssi);
                let error = float_rssi - approx_rssi as f32;
                assert!(error.abs() < DELTA);
            }
        }
    }

    #[test]
    fn packet_rssi_rounds_negative_snr_correction() {
        // -7.5 dB rounds up to -7; -7.75 dB rounds to -8, where truncating
        // gave -7.
        assert_eq!(
            packet_rssi(SX1276_RSSI_OFFSET_HF, 40, -30),
            SX1276_RSSI_OFFSET_HF + 40 - 7
        );
        assert_eq!(
            packet_rssi(SX1276_RSSI_OFFSET_HF, 40, -31),
            SX1276_RSSI_OFFSET_HF + 40 - 8
        );
        assert_eq!(
            packet_rssi(SX1276_RSSI_OFFSET_HF, 40, 4),
            SX1276_RSSI_OFFSET_HF + linearize_rssi(40)
        );
    }
}
