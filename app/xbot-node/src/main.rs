//! Command-line demonstration of the setpoint mapper. The mission link and RPi
//! service transport are added at build step 6.

use std::env;

use xbot_core::protocol::CRSF_CHANNEL_COUNT;
use xbot_node::setpoints::{map_channels, ChannelMap};

fn main() {
    let mut channels = [992u16; CRSF_CHANNEL_COUNT];
    let arguments: Vec<String> = env::args().skip(1).collect();
    if arguments.len() != CRSF_CHANNEL_COUNT {
        println!("usage: xbot-node <ch1> ... <ch8> (remaining channels centre at 992)");
        return;
    }
    for (index, argument) in arguments.iter().enumerate() {
        match argument.parse::<u16>() {
            Ok(value) => channels[index] = value,
            Err(_) => {
                println!("ERR invalid channel value");
                return;
            }
        }
    }
    let map = ChannelMap {
        steering: 0,
        throttle: 1,
        arm: 2,
        mode: 3,
        rate_limit: 4,
        center: 992,
        half_span: 819,
    };
    match map_channels(&channels, &map, 0.15) {
        Ok(setpoint) => println!(
            "throttle={} steer={} armed={}",
            setpoint.throttle, setpoint.steer, setpoint.armed
        ),
        Err(error) => println!("ERR {error}"),
    }
}
