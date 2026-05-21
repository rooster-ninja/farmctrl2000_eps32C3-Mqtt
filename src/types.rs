use serde::{Deserialize, Serialize};

/// Incoming MQTT command to set a GPIO pin state.
/// Topic: `{device_id}/gpio/cmd`
/// Example: `{"pin":1,"state":true}`
#[derive(Deserialize, Serialize, Debug)]
pub struct GpioCommand {
    /// GPIO pin number (1–4)
    pub pin: u8,
    /// true = HIGH, false = LOW
    pub state: bool,
}

/// Outgoing MQTT analog readings from ADS1115 channels 0–3.
/// Topic: `{device_id}/analog`
/// Example: `{"ch0":1234,"ch1":5678,"ch2":9012,"ch3":3456}`
#[derive(Serialize, Debug)]
pub struct AnalogReading {
    pub ch0: i16,
    pub ch1: i16,
    pub ch2: i16,
    pub ch3: i16,
}
