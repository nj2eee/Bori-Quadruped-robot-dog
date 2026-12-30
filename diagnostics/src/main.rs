// Read-only telemetry service. The ROS adapter sends one JSON object per line.
use serde_json::{json, Value};
use std::{
    env,
    fs::{self, File, OpenOptions},
    io::{self, BufRead, Write},
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    thread,
    time::{Instant, SystemTime, UNIX_EPOCH},
};
use tiny_http::{Header, Method, Response, Server};

fn now() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis()
}
struct Recorder {
    dir: PathBuf,
    file: File,
    size: u64,
    limit: u64,
    keep: usize,
}
impl Recorder {
    fn new(dir: &Path, limit: u64, keep: usize) -> io::Result<Self> {
        fs::create_dir_all(dir)?;
        let file = OpenOptions::new()
            .append(true)
            .create(true)
            .open(dir.join("flight.ndjson"))?;
        let size = file.metadata()?.len();
        let mut r = Self {
            dir: dir.to_owned(),
            file,
            size,
            limit,
            keep,
        };
        if size > 0 {
            r.rotate()?;
        }
        Ok(r)
    }
    fn rotate(&mut self) -> io::Result<()> {
        self.file.sync_data()?;
        for i in (1..=self.keep).rev() {
            let from = self.dir.join(if i == 1 {
                "flight.ndjson".into()
            } else {
                format!("flight.{}.ndjson", i - 1)
            });
            if from.try_exists()? {
                fs::rename(from, self.dir.join(format!("flight.{i}.ndjson")))?;
            }
        }
        self.file = File::create(self.dir.join("flight.ndjson"))?;
        self.size = 0;
        Ok(())
    }
    fn record(&mut self, value: &Value, sync: bool) -> io::Result<()> {
        let mut bytes = serde_json::to_vec(value)?;
        bytes.push(b'\n');
        if self.size > 0 && self.size + bytes.len() as u64 > self.limit {
            self.rotate()?;
        }
        self.file.write_all(&bytes)?;
        self.size += bytes.len() as u64;
        if sync {
            self.file.sync_data()?;
        }
        Ok(())
    }
}

fn enrich(v: &mut Value) {
    v["received_ms"] = json!(now());
    if let Some(a) = v["torque_nm"].as_array() {
        let peak = a
            .iter()
            .filter_map(Value::as_f64)
            .map(f64::abs)
            .fold(0., f64::max);
        v["peak_nm"] = json!(peak);
        v["rms_nm"] = json!((v["torque_nm"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(Value::as_f64)
            .map(|x| x * x)
            .sum::<f64>()
            / 12.)
            .sqrt());
    }
    if let Some(values) = v["allowed"].as_array() {
        if let [x, y, z] = values.as_slice() {
            let f = x.as_f64().unwrap_or_default();
            let gait = if f > 0.25 {
                "Run"
            } else if f.abs() > 0.001 || y.as_f64().unwrap_or_default().abs() > 0.001 {
                "Walk"
            } else if z.as_f64().unwrap_or_default().abs() > 0.001 {
                "Turn"
            } else {
                "Idle"
            };
            v["mode"] = json!(gait);
        }
    }
    let mut alerts = Vec::new();
    for key in ["imu", "feet", "command_deg", "guard"] {
        if v[key].is_null() {
            alerts.push(format!("{key} missing"));
        }
    }
    if let Some(g) = v["guard"].as_str() {
        if !matches!(g, "normal" | "idle") {
            alerts.push(g.to_owned());
        }
    }
    if v["estop"] == true {
        alerts.push("Emergency stop".into());
    }
    if v["imu"].as_array().is_some_and(|a| {
        a.iter()
            .take(2)
            .any(|n| n.as_f64().unwrap_or(0.).abs() > 30.)
    }) {
        alerts.push("Tilt over 30 deg".into());
    }
    v["alerts"] = json!(alerts);
}
#[derive(Default)]
struct State {
    sample: Value,
    at: Option<Instant>,
    count: u64,
    error: Option<String>,
    events: Vec<Value>,
}
impl State {
    fn snapshot(&self) -> Value {
        let age = self.at.map(|t| t.elapsed().as_millis());
        let live = age.is_some_and(|ms| ms < 1000);
        json!({"live":live,"age_ms":age,"samples":self.count,"error":self.error,"events":self.events,
        "data":if live {&self.sample} else {&Value::Null}})
    }
}
fn ingest(state: Arc<Mutex<State>>, mut recorder: Recorder) {
    let mut previous = Value::Null;
    let mut last_sync = Instant::now();
    for line in io::stdin().lock().lines() {
        let Ok(line) = line else { break };
        let Ok(mut v) = serde_json::from_str::<Value>(&line) else {
            continue;
        };
        if !v.is_object() {
            continue;
        }
        let camera = v.as_object_mut().unwrap().remove("camera");
        enrich(&mut v);
        let status = json!([v["guard"], v["alerts"], v["action"], v["armed"]]);
        let change = status != previous;
        let sync = change || last_sync.elapsed().as_secs() >= 1;
        let result = recorder.record(&v, sync);
        if sync {
            last_sync = Instant::now();
        }
        let mut s = state.lock().unwrap();
        match result {
            Ok(()) => s.count += 1,
            Err(e) => {
                if s.error.is_none() {
                    eprintln!("Recorder error: {e}");
                }
                s.error = Some(e.to_string());
            }
        }
        if change {
            s.events.insert(0,json!({"time":v["received_ms"],"guard":v["guard"],"alerts":v["alerts"],"action":v["action"],"armed":v["armed"]}));
            s.events.truncate(12);
            previous = status;
        }
        if let Some(image) = camera {
            v["camera"] = image;
        }
        s.sample = v;
        s.at = Some(Instant::now());
    }
    let _ = recorder.file.sync_data();
    state.lock().unwrap().at = None;
}
fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let dir = PathBuf::from(env::var_os("BORI_LOG_DIR").unwrap_or_else(|| "bori-logs".into()));
    let port: u16 = env::var("BORI_PORT")
        .unwrap_or_else(|_| "8787".into())
        .parse()?;
    let server = Server::http(("127.0.0.1", port))?;
    let recorder = Recorder::new(&dir, 8 * 1024 * 1024, 7)?;
    eprintln!("BORI http://127.0.0.1:{port}  logs: {}", dir.display());
    let state = Arc::new(Mutex::new(State::default()));
    let input = state.clone();
    let reader = thread::spawn(move || ingest(input, recorder));
    while !reader.is_finished() {
        let Some(req) = server.recv_timeout(std::time::Duration::from_millis(250))? else {
            continue;
        };
        let (body, mime, code) = match (req.method(), req.url()) {
            (&Method::Get, "/") => (
                include_str!("../index.html").replace(
                    "/*INITIAL*/{}",
                    &state
                        .lock()
                        .unwrap()
                        .snapshot()
                        .to_string()
                        .replace('<', "\\u003c"),
                ),
                "text/html; charset=utf-8",
                200,
            ),
            (&Method::Get, "/api/state") => (
                state.lock().unwrap().snapshot().to_string(),
                "application/json",
                200,
            ),
            _ => ("Not found".into(), "text/plain", 404),
        };
        let mut resp = Response::from_string(body).with_status_code(code);
        for (key, val) in [
            ("Content-Type", mime),
            ("Cache-Control", "no-store"),
            ("X-Frame-Options", "DENY"),
            ("Cross-Origin-Resource-Policy", "same-origin"),
        ] {
            resp.add_header(Header::from_bytes(key, val).unwrap());
        }
        let _ = req.respond(resp);
    }
    reader.join().expect("telemetry thread failed");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn missing_and_tilt() {
        let mut v = json!({"imu":[-31,0,0],"guard":"imu_stop","estop":true,"torque_nm":[-1.2,0.3]});
        enrich(&mut v);
        assert_eq!(v["peak_nm"], 1.2);
        assert_eq!(v["alerts"].as_array().unwrap().len(), 5);
    }
    #[test]
    fn stale_hides_values() {
        let s = State {
            at: Some(Instant::now() - std::time::Duration::from_secs(2)),
            sample: json!({"armed":true}),
            ..Default::default()
        };
        assert!(s.snapshot()["data"].is_null());
    }
    #[test]
    fn bounded_and_restart() {
        let dir = env::temp_dir().join(format!("bori-test-{}-{}", std::process::id(), now()));
        fs::create_dir(&dir).unwrap();
        let mut r = Recorder::new(&dir, 9, 2).unwrap();
        for i in 0..5 {
            r.record(&json!({"i":i}), true).unwrap();
        }
        assert_eq!(fs::read_dir(&dir).unwrap().count(), 3);
        drop(r);
        let _next = Recorder::new(&dir, 9, 2).unwrap();
        assert_eq!(
            fs::read_to_string(dir.join("flight.1.ndjson"))
                .unwrap()
                .trim(),
            r#"{"i":4}"#
        );
        fs::remove_dir_all(dir).unwrap();
    }
}
