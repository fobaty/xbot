//! Runtime configuration for the mission service.
//!
//! Numeric robot limits come from `robot.toml` at build time. This file owns
//! only deployment facts: bind address, serial device and the local web
//! password.

use std::fs;
use std::net::SocketAddr;
use std::path::Path;

use serde::Deserialize;

/// Minimum password length accepted by the service. The installer generates a
/// longer random value; this guard only prevents an accidental empty login.
const MIN_PASSWORD_LEN: usize = 8;

#[derive(Clone, Debug, Deserialize)]
pub struct Config {
    pub server: ServerConfig,
    pub link: LinkConfig,
    #[serde(default)]
    pub ui: UiConfig,
}

#[derive(Clone, Debug, Deserialize)]
pub struct ServerConfig {
    pub bind: String,
    pub password: String,
}

#[derive(Clone, Debug, Deserialize)]
pub struct LinkConfig {
    pub device: String,
}

#[derive(Clone, Debug, Deserialize)]
pub struct UiConfig {
    #[serde(default = "default_name")]
    pub name: String,
}

fn default_name() -> String {
    "XBOT".to_owned()
}

impl Default for UiConfig {
    fn default() -> Self {
        Self {
            name: default_name(),
        }
    }
}

impl Config {
    /// Reads and validates the deployment configuration.
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|error| format!("cannot read {}: {error}", path.display()))?;
        Self::parse(&text)
    }

    /// Parses a configuration string. Kept separate so tests do not touch the
    /// filesystem.
    pub fn parse(text: &str) -> Result<Self, String> {
        let config: Self =
            toml::from_str(text).map_err(|error| format!("invalid config: {error}"))?;
        config.validate()?;
        Ok(config)
    }

    pub fn validate(&self) -> Result<(), String> {
        let bind: SocketAddr = self
            .server
            .bind
            .parse()
            .map_err(|error| format!("invalid [server] bind: {error}"))?;
        if bind.port() == 0 {
            return Err("[server] bind must use a non-zero port".to_owned());
        }
        if self.server.password.len() < MIN_PASSWORD_LEN {
            return Err(format!(
                "[server] password must contain at least {MIN_PASSWORD_LEN} characters"
            ));
        }
        if self.link.device.trim().is_empty() {
            return Err("[link] device must not be empty".to_owned());
        }
        if self.ui.name.trim().is_empty() {
            return Err("[ui] name must not be empty".to_owned());
        }
        Ok(())
    }

    pub fn bind_address(&self) -> Result<SocketAddr, String> {
        self.server
            .bind
            .parse()
            .map_err(|error| format!("invalid [server] bind: {error}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> &'static str {
        r#"
[server]
bind = "0.0.0.0:8080"
password = "correct horse battery"

[link]
device = "/dev/serial0"

[ui]
name = "XBOT bench"
"#
    }

    #[test]
    fn a_complete_configuration_parses() {
        let config = Config::parse(sample()).unwrap();
        assert_eq!(config.ui.name, "XBOT bench");
        assert_eq!(config.bind_address().unwrap().port(), 8080);
    }

    #[test]
    fn an_absent_ui_section_uses_the_default_name() {
        let text = sample().replace("[ui]\nname = \"XBOT bench\"\n", "");
        let config = Config::parse(&text).unwrap();
        assert_eq!(config.ui.name, "XBOT");
    }

    #[test]
    fn short_passwords_and_bad_addresses_are_rejected() {
        let short = sample().replace("correct horse battery", "short");
        assert!(Config::parse(&short).is_err());
        let bad = sample().replace("0.0.0.0:8080", "not-an-address");
        assert!(Config::parse(&bad).is_err());
    }
}
