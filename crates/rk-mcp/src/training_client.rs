//! Zero-dependency loopback HTTP/1.1 client for `training/training_bridge.py`.
//!
//! Uses only `std::net::TcpStream` so `rk-mcp` stays free of external HTTP client
//! crates. Strictly confines requests to loopback hosts (`127.0.0.1`, `localhost`,
//! `[::1]`) to match the training bridge's security invariants.

use std::io::{Read, Write};
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, TcpStream};
use std::time::Duration;

use serde_json::Value;

pub const DEFAULT_TRAINING_BRIDGE_URL: &str = "http://127.0.0.1:7799";
pub const DEFAULT_BRIDGE_TIMEOUT: Duration = Duration::from_secs(15);
pub const COLAB_NEW_TIMEOUT: Duration = Duration::from_secs(330);
pub const AUDIT_TIMEOUT: Duration = Duration::from_secs(130);
const MAX_BRIDGE_RESPONSE_BYTES: usize = 1_048_576;

/// Validates that `raw` is an `http://` URL pointing strictly to a loopback host
/// with no extra path, query, or fragment, returning `(host, port, SocketAddr)`.
pub fn parse_loopback_bridge_url(raw: &str) -> Result<(String, u16, SocketAddr), String> {
    let trimmed = raw.trim().trim_end_matches('/');
    let rest = trimmed
        .strip_prefix("http://")
        .ok_or_else(|| format!("Training bridge URL must start with http:// (got `{raw}`)."))?;
    if rest.contains('/') || rest.contains('?') || rest.contains('#') {
        return Err(format!(
            "Training bridge URL must not include a path, query, or fragment (got `{raw}`)."
        ));
    }

    let (host_str, port_str) = if let Some(after_open) = rest.strip_prefix('[') {
        let (addr, after_close) = after_open
            .split_once(']')
            .ok_or_else(|| format!("Invalid IPv6 host in training bridge URL `{raw}`."))?;
        let port = after_close
            .strip_prefix(':')
            .ok_or_else(|| format!("Missing port in training bridge URL `{raw}`."))?;
        (addr, port)
    } else if let Some((h, p)) = rest.rsplit_once(':') {
        (h, p)
    } else {
        (rest, "7799")
    };

    let port: u16 = port_str
        .parse()
        .map_err(|_| format!("Invalid port `{port_str}` in training bridge URL `{raw}`."))?;
    if port == 0 {
        return Err("Training bridge port must be between 1 and 65535.".to_string());
    }

    let ip = if host_str.eq_ignore_ascii_case("localhost") || host_str == "127.0.0.1" {
        IpAddr::V4(Ipv4Addr::LOCALHOST)
    } else if host_str == "::1" {
        IpAddr::V6(Ipv6Addr::LOCALHOST)
    } else {
        return Err(format!(
            "Training bridge URL must target loopback only (127.0.0.1, localhost, or [::1]); got `{host_str}`."
        ));
    };

    let host_header = if ip.is_ipv6() {
        format!("[{host_str}]")
    } else {
        host_str.to_string()
    };
    Ok((host_header, port, SocketAddr::new(ip, port)))
}

/// Sends a single loopback HTTP/1.1 request to `training/training_bridge.py` and
/// returns the parsed JSON body on HTTP 2xx.
pub fn bridge_request(
    base_url: Option<&str>,
    method: &str,
    path: &str,
    body: Option<&Value>,
    timeout: Duration,
) -> Result<Value, String> {
    let url = base_url.unwrap_or(DEFAULT_TRAINING_BRIDGE_URL);
    let (host, port, addr) = parse_loopback_bridge_url(url)?;

    let body_bytes = match body {
        Some(v) => serde_json::to_vec(v).map_err(|e| format!("Failed to encode JSON: {e}"))?,
        None => Vec::new(),
    };

    let mut stream = TcpStream::connect_timeout(&addr, Duration::from_secs(5)).map_err(|e| {
        format!(
            "Training bridge unreachable at http://{host}:{port} ({e}). Start it with `python3 training/training_bridge.py --port {port}`."
        )
    })?;
    let _ = stream.set_read_timeout(Some(timeout));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(10)));

    let mut req = format!("{method} {path} HTTP/1.1\r\nHost: {host}:{port}\r\nConnection: close\r\n");
    if !body_bytes.is_empty() {
        req.push_str("Content-Type: application/json\r\n");
        req.push_str(&format!("Content-Length: {}\r\n", body_bytes.len()));
    } else if method.eq_ignore_ascii_case("POST") {
        req.push_str("Content-Length: 0\r\n");
    }
    req.push_str("\r\n");

    let mut wire = req.into_bytes();
    wire.extend_from_slice(&body_bytes);

    stream
        .write_all(&wire)
        .and_then(|()| stream.flush())
        .map_err(|e| format!("Failed to send request to training bridge: {e}"))?;

    let mut raw = Vec::new();
    stream
        .take(MAX_BRIDGE_RESPONSE_BYTES as u64)
        .read_to_end(&mut raw)
        .map_err(|e| format!("Failed reading response from training bridge: {e}"))?;

    let (status_code, body_slice) = split_http_response(&raw)?;
    let parsed: Value = serde_json::from_slice(body_slice)
        .map_err(|e| format!("Training bridge returned invalid JSON (HTTP {status_code}): {e}"))?;

    if !(200..300).contains(&status_code) {
        let msg = parsed
            .get("error")
            .and_then(Value::as_str)
            .map(ToString::to_string)
            .unwrap_or_else(|| format!("HTTP {status_code}"));
        return Err(format!("Training bridge error (HTTP {status_code}): {msg}"));
    }
    Ok(parsed)
}

fn split_http_response(raw: &[u8]) -> Result<(u16, &[u8]), String> {
    let sep = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .ok_or_else(|| "Malformed HTTP response from training bridge.".to_string())?;
    let head = std::str::from_utf8(&raw[..sep])
        .map_err(|_| "Non-UTF-8 HTTP headers from training bridge.".to_string())?;
    let status_line = head
        .lines()
        .next()
        .ok_or_else(|| "Empty HTTP status line from training bridge.".to_string())?;
    let code: u16 = status_line
        .split_whitespace()
        .nth(1)
        .and_then(|tok| tok.parse().ok())
        .ok_or_else(|| format!("Unparseable HTTP status line: `{status_line}`"))?;
    Ok((code, &raw[sep + 4..]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use std::net::TcpListener;
    use std::thread;

    #[test]
    fn validates_loopback_urls_strictly() {
        assert!(parse_loopback_bridge_url("http://127.0.0.1:7799").is_ok());
        assert!(parse_loopback_bridge_url("http://localhost:7799/").is_ok());
        assert!(parse_loopback_bridge_url("http://[::1]:7799").is_ok());

        assert!(parse_loopback_bridge_url("https://127.0.0.1:7799").is_err());
        assert!(parse_loopback_bridge_url("http://example.com:7799").is_err());
        assert!(parse_loopback_bridge_url("http://127.0.0.1:7799/extra").is_err());
        assert!(parse_loopback_bridge_url("http://127.0.0.1:0").is_err());
    }

    #[test]
    fn sends_get_and_post_and_surfaces_http_errors() {
        let listener = TcpListener::bind("127.0.0.1:0").expect("bind mock bridge");
        let addr = listener.local_addr().expect("local addr");
        let handle = thread::spawn(move || {
            for idx in 0..3 {
                let (mut sock, _) = listener.accept().expect("accept");
                let mut buf = [0u8; 2048];
                let n = sock.read(&mut buf).expect("read");
                let req = String::from_utf8_lossy(&buf[..n]);
                let (status, body) = match idx {
                    0 => {
                        assert!(req.starts_with("GET /health HTTP/1.1"), "{req}");
                        ("200 OK", r#"{"ok":true,"job_state":"idle"}"#)
                    }
                    1 => {
                        assert!(req.starts_with("POST /train/start HTTP/1.1"), "{req}");
                        assert!(req.contains(r#""backend":"colab""#), "{req}");
                        ("202 Accepted", r#"{"ok":true}"#)
                    }
                    _ => (
                        "409 Conflict",
                        r#"{"error":"A training job is already running."}"#,
                    ),
                };
                let resp = format!(
                    "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                    body.len()
                );
                sock.write_all(resp.as_bytes()).expect("write");
            }
        });

        let url = format!("http://127.0.0.1:{}", addr.port());
        let health = bridge_request(Some(&url), "GET", "/health", None, DEFAULT_BRIDGE_TIMEOUT)
            .expect("health ok");
        assert_eq!(health["ok"], true);

        let start = bridge_request(
            Some(&url),
            "POST",
            "/train/start",
            Some(&json!({"backend": "colab"})),
            DEFAULT_BRIDGE_TIMEOUT,
        )
        .expect("start accepted");
        assert_eq!(start["ok"], true);

        let err = bridge_request(Some(&url), "POST", "/train/start", Some(&json!({})), DEFAULT_BRIDGE_TIMEOUT)
            .expect_err("conflict should error");
        assert!(err.contains("409") && err.contains("already running"), "{err}");

        handle.join().expect("join mock server");
    }
}
