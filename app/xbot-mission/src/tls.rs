//! Local certificate authority and HTTPS leaf provisioning.
//!
//! The robot usually serves its own access point without an uplink, so a
//! public CA cannot issue a certificate. The service keeps one long-lived
//! local CA in `tls_dir` and signs a short-lived ECDSA P-256 leaf for the
//! configured names. Clients trust the CA once, and leaf rotation stays
//! invisible because the CA and its key never change.

use std::fs::{self, OpenOptions};
use std::io::Write;
use std::net::IpAddr;
use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime};

use rcgen::string::Ia5String;
use rcgen::{
    BasicConstraints, CertificateParams, DnType, ExtendedKeyUsagePurpose, IsCa, Issuer, KeyPair,
    KeyUsagePurpose, SanType,
};
use time::{Duration as TimeDuration, OffsetDateTime};

const CA_CERT_FILE: &str = "ca.pem";
const CA_KEY_FILE: &str = "ca.key";
const LEAF_CERT_FILE: &str = "server.pem";
const LEAF_KEY_FILE: &str = "server.key";
const LEAF_NAMES_FILE: &str = "server.names";

/// Apple clients reject TLS server certificates whose validity span exceeds
/// 398 days. With the one-day backdated notBefore, 396 days give a 397-day
/// span, and the leaf is still rotated well before it expires.
const LEAF_VALID_DAYS: i64 = 396;
const CA_VALID_DAYS: i64 = 3650;
const LEAF_RENEW_AFTER: Duration = Duration::from_secs(300 * 24 * 60 * 60);

/// Files the HTTPS listener needs and the CA certificate clients must trust.
#[derive(Clone, Debug)]
pub struct TlsPaths {
    pub ca_cert: PathBuf,
    pub cert: PathBuf,
    pub key: PathBuf,
}

/// Creates the CA and leaf on first start, or reuses them when they still
/// match the configured names and the leaf is not due for rotation.
pub fn provision(dir: &Path, names: &[String]) -> Result<TlsPaths, String> {
    fs::create_dir_all(dir).map_err(|error| format!("cannot create {}: {error}", dir.display()))?;
    let paths = TlsPaths {
        ca_cert: dir.join(CA_CERT_FILE),
        cert: dir.join(LEAF_CERT_FILE),
        key: dir.join(LEAF_KEY_FILE),
    };
    let ca = load_or_create_ca(dir)?;
    if ca.fresh || leaf_needs_issue(dir, &paths, names) {
        issue_leaf(dir, &paths, names, ca.params, ca.key)?;
    }
    Ok(paths)
}

struct Ca {
    params: CertificateParams,
    key: KeyPair,
    /// True when a new CA was written, which invalidates every existing leaf.
    fresh: bool,
}

fn ca_params() -> CertificateParams {
    let mut params = CertificateParams::default();
    params.is_ca = IsCa::Ca(BasicConstraints::Unconstrained);
    params.key_usages = vec![KeyUsagePurpose::KeyCertSign, KeyUsagePurpose::CrlSign];
    params
        .distinguished_name
        .push(DnType::OrganizationName, "XBOT");
    params
        .distinguished_name
        .push(DnType::CommonName, "XBOT Local CA");
    params
}

fn load_or_create_ca(dir: &Path) -> Result<Ca, String> {
    let cert_path = dir.join(CA_CERT_FILE);
    let key_path = dir.join(CA_KEY_FILE);
    let has_cert = cert_path.exists();
    let has_key = key_path.exists();
    if has_cert && has_key {
        let cert = fs::read(&cert_path)
            .map_err(|error| format!("cannot read {}: {error}", cert_path.display()))?;
        if !cert.starts_with(b"-----BEGIN CERTIFICATE-----") {
            return Err(format!(
                "{} is not a PEM certificate; remove the CA files to regenerate them",
                cert_path.display()
            ));
        }
        let key_text = fs::read_to_string(&key_path)
            .map_err(|error| format!("cannot read {}: {error}", key_path.display()))?;
        let key = KeyPair::from_pem(&key_text)
            .map_err(|error| format!("cannot parse {}: {error}", key_path.display()))?;
        return Ok(Ca {
            params: ca_params(),
            key,
            fresh: false,
        });
    }
    if has_cert || has_key {
        // A crash between writing the two CA files leaves a half pair; a new
        // CA is the only consistent way out and clients must re-trust it.
        log::warn!(
            "incomplete CA in {}; generating a new local CA",
            dir.display()
        );
    }
    let key = KeyPair::generate_for(&rcgen::PKCS_ECDSA_P256_SHA256)
        .map_err(|error| format!("cannot generate CA key: {error}"))?;
    let now = OffsetDateTime::now_utc();
    let mut params = ca_params();
    params.not_before = now - TimeDuration::days(1);
    params.not_after = now + TimeDuration::days(CA_VALID_DAYS);
    let cert = params
        .self_signed(&key)
        .map_err(|error| format!("cannot sign CA certificate: {error}"))?;
    // The key goes first so a crash cannot leave a certificate whose key is
    // missing; the next start sees the half pair and regenerates both.
    write_file(&key_path, key.serialize_pem().as_bytes(), true)?;
    write_file(&cert_path, cert.pem().as_bytes(), false)?;
    Ok(Ca {
        params,
        key,
        fresh: true,
    })
}

fn leaf_needs_issue(dir: &Path, paths: &TlsPaths, names: &[String]) -> bool {
    if !paths.cert.exists() || !paths.key.exists() {
        return true;
    }
    let expected_names = names.join("\n");
    if fs::read_to_string(dir.join(LEAF_NAMES_FILE))
        .ok()
        .as_deref()
        != Some(&expected_names)
    {
        return true;
    }
    let key_text = match fs::read_to_string(&paths.key) {
        Ok(text) => text,
        Err(_) => return true,
    };
    if KeyPair::from_pem(&key_text).is_err() {
        return true;
    }
    match fs::metadata(&paths.cert).and_then(|meta| meta.modified()) {
        Ok(modified) => needs_renewal(modified, SystemTime::now()),
        Err(_) => true,
    }
}

fn needs_renewal(modified: SystemTime, now: SystemTime) -> bool {
    match now.duration_since(modified) {
        Ok(age) => age > LEAF_RENEW_AFTER,
        // A clock reset behind the file timestamp must not cause a new leaf on
        // every start; the certificate was still issued recently in wall time.
        Err(_) => false,
    }
}

fn issue_leaf(
    dir: &Path,
    paths: &TlsPaths,
    names: &[String],
    ca_params: CertificateParams,
    ca_key: KeyPair,
) -> Result<(), String> {
    let key = KeyPair::generate_for(&rcgen::PKCS_ECDSA_P256_SHA256)
        .map_err(|error| format!("cannot generate leaf key: {error}"))?;
    let now = OffsetDateTime::now_utc();
    let mut params = CertificateParams::default();
    params.subject_alt_names = san_types(names)?;
    params.distinguished_name.push(DnType::CommonName, "XBOT");
    params.is_ca = IsCa::NoCa;
    params.key_usages = vec![KeyUsagePurpose::DigitalSignature];
    params.extended_key_usages = vec![ExtendedKeyUsagePurpose::ServerAuth];
    params.not_before = now - TimeDuration::days(1);
    params.not_after = now + TimeDuration::days(LEAF_VALID_DAYS);
    let issuer = Issuer::new(ca_params, ca_key);
    let cert = params
        .signed_by(&key, &issuer)
        .map_err(|error| format!("cannot sign leaf certificate: {error}"))?;
    write_file(&paths.key, key.serialize_pem().as_bytes(), true)?;
    write_file(&paths.cert, cert.pem().as_bytes(), false)?;
    write_file(
        &dir.join(LEAF_NAMES_FILE),
        names.join("\n").as_bytes(),
        false,
    )?;
    Ok(())
}

fn san_types(names: &[String]) -> Result<Vec<SanType>, String> {
    names
        .iter()
        .map(|name| match name.parse::<IpAddr>() {
            Ok(ip) => Ok(SanType::IpAddress(ip)),
            Err(_) if !is_dns_name(name) => Err(format!("invalid TLS name {name:?}")),
            Err(_) => Ia5String::try_from(name.as_str())
                .map(SanType::DnsName)
                .map_err(|_| format!("invalid TLS name {name:?}")),
        })
        .collect()
}

fn is_dns_name(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= 253
        && name
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || matches!(byte, b'-' | b'.'))
}

/// Writes via a sibling temporary file and rename so a crash never leaves a
/// truncated certificate or key at the final path.
fn write_file(path: &Path, contents: &[u8], secret: bool) -> Result<(), String> {
    let mut temporary = path.as_os_str().to_owned();
    temporary.push(".tmp");
    let temporary = PathBuf::from(temporary);
    let mut options = OpenOptions::new();
    options.write(true).create(true).truncate(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(if secret { 0o600 } else { 0o644 });
    }
    let mut file = options
        .open(&temporary)
        .map_err(|error| format!("cannot write {}: {error}", temporary.display()))?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        // An existing temp file keeps its old mode across truncation.
        let mode = if secret { 0o600 } else { 0o644 };
        file.set_permissions(fs::Permissions::from_mode(mode))
            .map_err(|error| format!("cannot chmod {}: {error}", temporary.display()))?;
    }
    file.write_all(contents)
        .map_err(|error| format!("cannot write {}: {error}", temporary.display()))?;
    fs::rename(&temporary, path)
        .map_err(|error| format!("cannot replace {}: {error}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    use axum::routing::get;
    use axum::Router;
    use axum_server::tls_rustls::RustlsConfig;
    use axum_server::Handle;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    fn scratch(name: &str) -> PathBuf {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/tmp")
            .join(format!("tls-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&path);
        path
    }

    #[test]
    fn first_start_writes_a_ca_and_leaf_with_private_keys_kept_private() {
        let dir = scratch("provision");
        let names = vec!["xbot.local".to_owned(), "192.168.11.1".to_owned()];
        let paths = provision(&dir, &names).unwrap();
        assert!(paths.ca_cert.exists());
        assert!(dir.join(CA_KEY_FILE).exists());
        assert!(paths.cert.exists());
        assert!(paths.key.exists());
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = |path: &Path| fs::metadata(path).unwrap().permissions().mode() & 0o777;
            assert_eq!(mode(&paths.ca_cert), 0o644);
            assert_eq!(mode(&paths.cert), 0o644);
            assert_eq!(mode(&dir.join(CA_KEY_FILE)), 0o600);
            assert_eq!(mode(&paths.key), 0o600);
        }
        let pem = fs::read_to_string(&paths.cert).unwrap();
        assert!(pem.starts_with("-----BEGIN CERTIFICATE-----"));
    }

    #[test]
    fn a_second_start_reuses_the_same_ca_and_leaf() {
        let dir = scratch("reuse");
        let names = vec!["xbot.local".to_owned()];
        let first = provision(&dir, &names).unwrap();
        let ca = fs::read(&first.ca_cert).unwrap();
        let leaf = fs::read(&first.cert).unwrap();
        let second = provision(&dir, &names).unwrap();
        assert_eq!(fs::read(&second.ca_cert).unwrap(), ca);
        assert_eq!(fs::read(&second.cert).unwrap(), leaf);
    }

    #[test]
    fn changed_names_rotate_the_leaf_but_keep_the_ca() {
        let dir = scratch("names");
        let first = provision(&dir, &["192.168.11.1".to_owned()]).unwrap();
        let ca = fs::read(&first.ca_cert).unwrap();
        let leaf = fs::read(&first.cert).unwrap();
        let second =
            provision(&dir, &["192.168.11.1".to_owned(), "xbot.local".to_owned()]).unwrap();
        assert_eq!(fs::read(&second.ca_cert).unwrap(), ca);
        assert_ne!(fs::read(&second.cert).unwrap(), leaf);
        assert_eq!(
            fs::read_to_string(dir.join(LEAF_NAMES_FILE)).unwrap(),
            "192.168.11.1\nxbot.local"
        );
    }

    #[test]
    fn an_incomplete_ca_pair_is_regenerated_with_a_matching_leaf() {
        let dir = scratch("incomplete");
        let names = vec!["xbot.local".to_owned()];
        let first = provision(&dir, &names).unwrap();
        let old_ca = fs::read(&first.ca_cert).unwrap();
        let old_leaf = fs::read(&first.cert).unwrap();
        fs::remove_file(dir.join(CA_KEY_FILE)).unwrap();
        let second = provision(&dir, &names).unwrap();
        assert_ne!(fs::read(&second.ca_cert).unwrap(), old_ca);
        assert_ne!(fs::read(&second.cert).unwrap(), old_leaf);
    }

    #[test]
    fn a_corrupt_ca_key_fails_instead_of_silently_rotating_trust() {
        let dir = scratch("corrupt-ca");
        provision(&dir, &["xbot.local".to_owned()]).unwrap();
        fs::write(dir.join(CA_KEY_FILE), "not a key").unwrap();
        let error = provision(&dir, &["xbot.local".to_owned()]).unwrap_err();
        assert!(error.contains(CA_KEY_FILE), "{error}");
    }

    #[test]
    fn a_leaf_is_renewed_only_after_the_renewal_window() {
        let modified = SystemTime::UNIX_EPOCH + Duration::from_secs(1_000_000);
        assert!(!needs_renewal(modified, modified + LEAF_RENEW_AFTER));
        assert!(needs_renewal(
            modified,
            modified + LEAF_RENEW_AFTER + Duration::from_secs(1)
        ));
        assert!(!needs_renewal(modified, modified - Duration::from_secs(60)));
    }

    #[test]
    fn invalid_names_are_rejected() {
        let error = san_types(&["bad name".to_owned()]).unwrap_err();
        assert!(error.contains("invalid TLS name"), "{error}");
    }

    #[tokio::test]
    async fn a_client_trusting_the_ca_completes_a_tls_request() {
        let dir = scratch("handshake");
        let names = vec!["localhost".to_owned(), "127.0.0.1".to_owned()];
        let paths = provision(&dir, &names).unwrap();
        let cert = tokio::fs::read(&paths.cert).await.unwrap();
        let key = tokio::fs::read(&paths.key).await.unwrap();
        let tls = RustlsConfig::from_pem(cert, key).await.unwrap();

        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let address = listener.local_addr().unwrap();
        let handle = Handle::new();
        let server = axum_server::from_tcp_rustls(listener, tls)
            .unwrap()
            .handle(handle.clone());
        let task = tokio::spawn(async move {
            server
                .serve(
                    Router::new()
                        .route("/healthz", get(|| async { "ok" }))
                        .into_make_service_with_connect_info::<std::net::SocketAddr>(),
                )
                .await
                .unwrap();
        });

        let ca_pem = fs::read_to_string(&paths.ca_cert).unwrap();
        let mut roots = rustls::RootCertStore::empty();
        for cert in rustls_pemfile::certs(&mut ca_pem.as_bytes()) {
            roots.add(cert.unwrap()).unwrap();
        }
        // Ring keeps the binary and handshake profile small on the Zero 2 W;
        // the deprecation only notes the missing post-quantum algorithms.
        #[allow(deprecated)]
        let provider = Arc::new(rustls::crypto::ring::default_provider());
        let config = rustls::ClientConfig::builder_with_provider(provider)
            .with_safe_default_protocol_versions()
            .unwrap()
            .with_root_certificates(roots)
            .with_no_client_auth();
        let connector = tokio_rustls::TlsConnector::from(Arc::new(config));
        let stream = tokio::net::TcpStream::connect(address).await.unwrap();
        let server_name = rustls::pki_types::ServerName::try_from("localhost").unwrap();
        let mut tls_stream = connector.connect(server_name, stream).await.unwrap();
        tls_stream
            .write_all(b"GET /healthz HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
            .await
            .unwrap();
        let mut response = Vec::new();
        tls_stream.read_to_end(&mut response).await.unwrap();
        let text = String::from_utf8_lossy(&response);
        assert!(text.starts_with("HTTP/1.1 200"), "{text}");
        assert!(text.ends_with("ok"), "{text}");

        handle.graceful_shutdown(Some(Duration::from_secs(1)));
        task.await.unwrap();
    }
}
