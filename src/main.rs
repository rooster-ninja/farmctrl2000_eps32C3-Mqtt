//! rusty_farm_ctrl_2000 — ESP32-C3 async I/O controller
//!
//! Digital outputs : GPIO 1-4  (MQTT-controlled, active HIGH)
//! Analog inputs   : ADS1115 ch0-ch3  via I2C, GPIO6=SDA / GPIO7=SCL
//! Transport       : WiFi → MQTT 3.1.1 (built-in minimal driver)
//! Config          : stored in `config` flash partition (0x310000, 4 KB)
//!
//! MQTT topics  ({id} = config.device_id):
//!   Subscribe  {id}/gpio/cmd   →  {"pin":1,"state":true}
//!   Publish    {id}/analog     ←  {"ch0":0,"ch1":0,"ch2":0,"ch3":0}

#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]

extern crate alloc;

use alloc::format;

use embassy_executor::Spawner;
use embassy_net::{
    Runner, Stack, StackResources,
    dns::DnsQueryType,
    tcp::TcpSocket,
};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embedded_hal_async::i2c::I2c;
use esp_alloc as _;
use esp_backtrace as _;
use esp_hal::{
    gpio::{AnyPin, Level, Output, OutputConfig, Pin},
    i2c::master::{Config as I2cConfig, I2c as HalI2c},
    interrupt::software::SoftwareInterruptControl,
    rng::Rng,
    timer::timg::TimerGroup,
};
use esp_radio::wifi::{
    Config as WifiConfig, ControllerConfig, Interface, WifiController,
    sta::StationConfig,
};
use esp_storage::FlashStorage;
use static_cell::StaticCell;

mod config;
mod mqtt_mini;
mod types;

use mqtt_mini::MiniMqtt;
use types::{AnalogReading, GpioCommand};

// Required for the ESP-IDF bootloader to locate app metadata.
esp_bootloader_esp_idf::esp_app_desc!();

// ─── ADS1115 async driver ────────────────────────────────────────────────────
//
// ADS1115 is I2C-only (ADDR pin to GND → address 0x48).
//
// Config register (16-bit, written MSB first):
//   Bit 15    OS  = 1    start single-shot
//   Bits 14:12 MUX       100=AIN0/GND  101=AIN1  110=AIN2  111=AIN3
//   Bits 11:9  PGA = 001 ±4.096 V full-scale
//   Bit 8      MODE= 1   single-shot
//   Bits 7:5   DR  = 100 128 SPS  (≈ 7.8 ms/conversion)
//   Bits 1:0   COMP_QUE=11 disable comparator
//
//   config_high = 1_MUX_001_1  →  ch0:0xC3  ch1:0xD3  ch2:0xE3  ch3:0xF3
//   config_low  = 1000_0011    →  0x83

const ADS_ADDR: u8 = 0x48;
const CFG_HIGH: [u8; 4] = [0xC3, 0xD3, 0xE3, 0xF3];
const CFG_LOW: u8 = 0x83;

async fn ads_read_channel<I: I2c>(i2c: &mut I, ch: usize) -> i16 {
    if let Err(e) = i2c.write(ADS_ADDR, &[0x01, CFG_HIGH[ch], CFG_LOW]).await {
        log::error!("ADS1115 ch{} config write: {:?}", ch, e);
    }
    Timer::after(Duration::from_millis(9)).await; // 128 SPS → 7.8 ms
    if let Err(e) = i2c.write(ADS_ADDR, &[0x00]).await {
        log::error!("ADS1115 ch{} pointer write: {:?}", ch, e);
    }
    let mut buf = [0u8; 2];
    if let Err(e) = i2c.read(ADS_ADDR, &mut buf).await {
        log::error!("ADS1115 ch{} read: {:?}", ch, e);
    }
    i16::from_be_bytes(buf)
}

async fn ads_read_all<I: I2c>(i2c: &mut I) -> AnalogReading {
    AnalogReading {
        ch0: ads_read_channel(i2c, 0).await,
        ch1: ads_read_channel(i2c, 1).await,
        ch2: ads_read_channel(i2c, 2).await,
        ch3: ads_read_channel(i2c, 3).await,
    }
}

// ─── Embassy tasks ────────────────────────────────────────────────────────────

/// Runs the embassy-net network runner. Must never exit.
#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, Interface<'static>>) {
    runner.run().await;
}

/// Manages the WiFi STA connection and reconnects on drop.
#[embassy_executor::task]
async fn wifi_task(mut controller: WifiController<'static>) {
    loop {
        match controller.connect_async().await {
            Ok(info) => {
                log::info!("WiFi connected: {:?}", info);
                controller.wait_for_disconnect_async().await.ok();
                log::warn!("WiFi disconnected, reconnecting…");
            }
            Err(e) => log::error!("WiFi connect error: {:?}", e),
        }
        Timer::after(Duration::from_secs(5)).await;
    }
}

// ─── Entry point ─────────────────────────────────────────────────────────────

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_alloc::heap_allocator!(size: 80 * 1024);

    // USB-serial debug output. Change to Debug for verbose logs.
    esp_println::logger::init_logger(log::LevelFilter::Info);

    let peripherals = esp_hal::init(esp_hal::Config::default());

    // Embassy scheduler: timer + software interrupt
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_int = SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_int.software_interrupt0);

    // ── Flash config ─────────────────────────────────────────────────────────
    let mut flash = FlashStorage::new(peripherals.FLASH);
    let cfg = config::load(&mut flash).unwrap_or_else(|| {
        panic!(
            "No config at 0x{:X}. Flash with: espflash erase-region 0x310000 0x1000 && \
             espflash write-bin 0x310000 config.bin",
            config::CONFIG_FLASH_OFFSET
        )
    });
    log::info!("Config loaded, device_id={}", cfg.device_id.as_str());

    // ── WiFi ─────────────────────────────────────────────────────────────────
    let sta_cfg = WifiConfig::Station(
        StationConfig::default()
            .with_ssid(cfg.wifi_ssid.as_str())
            .with_password(cfg.wifi_pass.as_str().into()),
    );
    let (wifi_ctrl, ifaces) = esp_radio::wifi::new(
        peripherals.WIFI,
        ControllerConfig::default().with_initial_config(sta_cfg),
    )
    .unwrap();

    // ── Network stack ─────────────────────────────────────────────────────────
    static RESOURCES: StaticCell<StackResources<4>> = StaticCell::new();
    let rng = Rng::new();
    let seed = (rng.random() as u64) << 32 | rng.random() as u64;

    let (stack, runner) = embassy_net::new(
        ifaces.station,
        embassy_net::Config::dhcpv4(Default::default()),
        RESOURCES.init(StackResources::new()),
        seed,
    );

    spawner.spawn(net_task(runner).unwrap());
    spawner.spawn(wifi_task(wifi_ctrl).unwrap());

    log::info!("Waiting for DHCP…");
    stack.wait_config_up().await;
    log::info!("IP: {:?}", stack.config_v4().map(|c| c.address));

    // ── Onboard LED — GPIO8, active-LOW (Super Mini v0) ─────────────────────
    // LOW = on, HIGH = off. Single blink = TX, double blink = RX command.
    let mut led = Output::new(peripherals.GPIO8.degrade(), Level::High, OutputConfig::default());

    // ── GPIO outputs 1–4 ─────────────────────────────────────────────────────
    let mut gpio_pins = [
        Output::new(peripherals.GPIO1.degrade(), Level::Low, OutputConfig::default()),
        Output::new(peripherals.GPIO2.degrade(), Level::Low, OutputConfig::default()),
        Output::new(peripherals.GPIO3.degrade(), Level::Low, OutputConfig::default()),
        Output::new(peripherals.GPIO4.degrade(), Level::Low, OutputConfig::default()),
    ];

    // ── I2C for ADS1115 (GPIO21=SDA, GPIO20=SCL) ─────────────────────────────
    let mut i2c = HalI2c::new(peripherals.I2C0, I2cConfig::default())
        .expect("I2C init failed")
        .with_sda(peripherals.GPIO21)
        .with_scl(peripherals.GPIO20)
        .into_async();

    // ── MQTT application loop ─────────────────────────────────────────────────
    loop {
        run_mqtt_session(stack, &mut gpio_pins, &mut i2c, &mut led, &cfg).await;
        log::warn!("MQTT session ended, retrying in 5 s…");
        Timer::after(Duration::from_secs(5)).await;
    }
}

// ─── Core application logic ───────────────────────────────────────────────────

async fn run_mqtt_session(
    stack: Stack<'static>,
    gpio_pins: &mut [Output<'_>; 4],
    i2c: &mut HalI2c<'_, esp_hal::Async>,
    led: &mut Output<'_>,
    cfg: &config::Config,
) {
    let broker_ip = resolve_host(&stack, cfg.mqtt_host.as_str()).await;
    log::info!("Connecting to MQTT broker {}:{}", cfg.mqtt_host.as_str(), cfg.mqtt_port);

    let mut tcp_rx = [0u8; 1024];
    let mut tcp_tx = [0u8; 1024];
    let mut socket = TcpSocket::new(stack, &mut tcp_rx, &mut tcp_tx);
    socket.set_timeout(Some(Duration::from_secs(15)));

    if let Err(e) = socket.connect((broker_ip, cfg.mqtt_port)).await {
        log::error!("TCP connect failed: {:?}", e);
        return;
    }
    log::info!("TCP connected");

    let mut mqtt = MiniMqtt::new(socket);

    if mqtt
        .connect(cfg.device_id.as_str(), cfg.mqtt_user.as_str(), cfg.mqtt_pass.as_str())
        .await
        .is_err()
    {
        log::error!("MQTT CONNECT rejected by broker");
        return;
    }
    log::info!("MQTT connected as '{}'", cfg.device_id.as_str());

    let cmd_topic   = format!("{}/gpio/cmd",   cfg.device_id.as_str());
    let data_topic  = format!("{}/analog",    cfg.device_id.as_str());
    let state_topic = format!("{}/gpio/state", cfg.device_id.as_str());

    // Tracks the last-known output level for each pin (index 0 = GPIO1 … 3 = GPIO4).
    let mut gpio_state = [false; 4];

    if mqtt.subscribe(&cmd_topic).await.is_err() {
        log::error!("MQTT SUBSCRIBE failed for {}", cmd_topic);
        return;
    }
    log::info!("Subscribed to '{}'", cmd_topic);
    log::info!("Publishing analog readings to '{}'", data_topic);

    let mut last_analog = Instant::now();
    let mut last_ping   = Instant::now();

    loop {
        // ── Receive with short timeout ────────────────────────────────────
        match with_timeout(Duration::from_millis(200), mqtt.read_packet()).await {
            Ok(Ok(Some(msg))) => {
                log::info!("RX  topic='{}' payload='{}'",
                    msg.topic.as_str(),
                    core::str::from_utf8(&msg.payload).unwrap_or("<binary>"));

                if msg.topic.ends_with("/gpio/cmd") {
                    match serde_json_core::from_slice::<GpioCommand>(&msg.payload) {
                        Ok((cmd, _)) => {
                            let idx = match cmd.pin {
                                1 => Some(0), 2 => Some(1),
                                3 => Some(2), 4 => Some(3),
                                n => { log::warn!("GPIO command: unknown pin {}", n); None }
                            };
                            if let Some(i) = idx {
                                if gpio_state[i] != cmd.state {
                                    apply_gpio(gpio_pins, &cmd);
                                    gpio_state[i] = cmd.state;

                                    // Publish state change
                                    let mut json = [0u8; 64];
                                    if let Ok(n) = serde_json_core::ser::to_slice(&cmd, &mut json) {
                                        let json_str = core::str::from_utf8(&json[..n]).unwrap_or("?");
                                        log::info!("TX  topic='{}' payload={}", state_topic, json_str);
                                        if mqtt.publish(&state_topic, &json[..n]).await.is_err() {
                                            log::error!("MQTT state publish failed");
                                            return;
                                        }
                                    }
                                } else {
                                    log::info!("GPIO{} already {}, no change", cmd.pin,
                                        if cmd.state { "HIGH" } else { "LOW" });
                                }
                            }
                            // Double-blink = command received
                            blink(led).await;
                            Timer::after(Duration::from_millis(60)).await;
                            blink(led).await;
                        }
                        Err(e) => log::warn!("Bad GPIO JSON: {:?}", e),
                    }
                }
            }
            Ok(Err(_)) => {
                log::error!("MQTT connection lost");
                return;
            }
            _ => {} // timeout or non-PUBLISH packet
        }

        // ── Analog publish every 1 s ──────────────────────────────────────
        if last_analog.elapsed() >= Duration::from_secs(1) {
            last_analog = Instant::now();
            let readings = ads_read_all(i2c).await;
            let mut json = [0u8; 128];
            if let Ok(n) = serde_json_core::ser::to_slice(&readings, &mut json) {
                let json_str = core::str::from_utf8(&json[..n]).unwrap_or("?");
                log::info!("TX  topic='{}' payload={}", data_topic, json_str);
                if mqtt.publish(&data_topic, &json[..n]).await.is_err() {
                    log::error!("MQTT publish failed");
                    return;
                }
                // Single blink = data published
                blink(led).await;
            }
        }

        // ── Keepalive PINGREQ every 30 s ──────────────────────────────────
        if last_ping.elapsed() >= Duration::from_secs(30) {
            last_ping = Instant::now();
            log::debug!("MQTT ping");
            if mqtt.ping().await.is_err() {
                log::error!("MQTT ping failed");
                return;
            }
        }
    }
}

// ─── Helpers ─────────────────────────────────────────────────────────────────

// idx is already validated by the caller (0–3 maps to GPIO1–4).
fn apply_gpio(pins: &mut [Output<'_>; 4], cmd: &GpioCommand) {
    let idx = (cmd.pin - 1) as usize;
    if cmd.state { pins[idx].set_high(); } else { pins[idx].set_low(); }
    log::info!("GPIO{} set {}", cmd.pin, if cmd.state { "HIGH" } else { "LOW" });
}

/// Pulse the onboard LED once (active-LOW: LOW = on).
async fn blink(led: &mut Output<'_>) {
    led.set_low();
    Timer::after(Duration::from_millis(40)).await;
    led.set_high();
}

async fn resolve_host(stack: &Stack<'static>, host: &str) -> embassy_net::IpAddress {
    if let Ok(addr) = host.parse::<embassy_net::Ipv4Address>() {
        return embassy_net::IpAddress::Ipv4(addr);
    }
    loop {
        match stack.dns_query(host, DnsQueryType::A).await {
            Ok(addrs) if !addrs.is_empty() => return addrs[0],
            _ => {
                log::warn!("DNS lookup failed for {host}, retrying…");
                Timer::after(Duration::from_secs(5)).await;
            }
        }
    }
}
