//! `look`, the picture of a scan the model may see when the user allows it, as each provider sends it; and a local model's
//! server, which is on this machine or nowhere.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use bimcraft_core::bridge::Access;
use bimcraft_core::engine::Session;
use serde_json::{Value, json};

use crate::net::{allowed, loopback};
use crate::testing::Fake;
use crate::{Call, Chat, Done, Line, Msg, Provider, anthropic, complete, gemini, openai, openrouter, tools, wire};

const KEY: &str = "sk-test-0123456789abcdef";
/// A PNG's first bytes in base64: what a picture looks like to the providers' clients.
const PNG: &str = "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mP8z8BQDwAEhQGAhKmMIQAAAABJRU5ErkJggg==";

/// A session with a scan of a box room 6 × 4 m, 2.7 m high: its points 50 mm apart, its cloud's id.
fn scanned() -> (Session, u64, tempfile::TempDir) {
    use std::fmt::Write;
    let dir = tempfile::tempdir().unwrap();
    let mut text = String::new();
    let mut put = |x: f64, y: f64, z: f64| {
        let _ = writeln!(text, "{:.3} {:.3} {:.3}", x / 1000.0, y / 1000.0, z / 1000.0);
    };
    for i in 0..=120 {
        for j in 0..=54 {
            let (a, z) = (f64::from(i) * 50.0, f64::from(j) * 50.0);
            put(a, 0.0, z);
            put(a, 4000.0, z);
            if i <= 80 {
                put(0.0, a, z);
                put(6000.0, a, z);
            }
        }
    }
    let path = dir.path().join("room.xyz");
    std::fs::write(&path, text).unwrap();
    let mut s = Session::new();
    let r = s.execute("point_cloud", &json!({"path": path.to_string_lossy(), "origin": "file"})).unwrap();
    (s, r["id"].as_u64().unwrap(), dir)
}

fn anthropic_reply(content: Value, stop: &str) -> String {
    json!({"content": content, "stop_reason": stop, "usage": {"input_tokens": 10, "output_tokens": 5}}).to_string()
}

fn drive(chat: &mut Chat, s: &mut Session) {
    let until = Instant::now() + Duration::from_secs(20);
    while chat.busy() {
        assert!(Instant::now() < until, "the turn did not end: {:?}", chat.log);
        if !chat.poll(s, Access::Edit) {
            std::thread::sleep(Duration::from_millis(2));
        }
    }
}

#[test]
fn look_is_refused_until_the_user_allows_pictures_and_then_sends_the_scan_as_a_picture() {
    let (mut s, cloud, _dir) = scanned();
    let call = json!([{"type": "tool_use", "id": "t1", "name": "look", "input": {"cloud": cloud, "size": 400}}]);
    let done = json!([{"type": "text", "text": "Four walls."}]);
    for pictures in [false, true] {
        let net = Arc::new(
            Fake::default().reply(200, anthropic_reply(call.clone(), "tool_use")).reply(200, anthropic_reply(done.clone(), "end_turn")),
        );
        let mut chat = Chat::new(net.clone());
        chat.pictures = pictures;
        chat.send("look at the scan", KEY);
        drive(&mut chat, &mut s);
        let sent: Value = serde_json::from_str(&net.seen()[1].body).unwrap();
        let result = &sent["messages"].as_array().unwrap().last().unwrap()["content"][0];
        assert_eq!(result["type"], "tool_result");
        if pictures {
            assert_eq!(result["is_error"], false, "{result}");
            let parts = result["content"].as_array().unwrap();
            assert!(parts[0]["text"].as_str().unwrap().contains("mm_per_px"), "the reply's words go as text");
            assert!(!parts[0]["text"].as_str().unwrap().contains("pngBase64"), "not the picture's bytes as text");
            assert_eq!(parts[1]["source"]["media_type"], "image/png");
            assert!(parts[1]["source"]["data"].as_str().unwrap().starts_with("iVBOR"), "a PNG");
        } else {
            assert_eq!(result["is_error"], true);
            assert!(result["content"].as_str().unwrap().contains("not let"), "{result}");
        }
        // The log shows the call, never the picture's bytes.
        assert!(chat.log.iter().all(|l| !matches!(l, Line::Used { result, .. } if result.contains("iVBOR"))));
    }
    // look or scan_look asked through execute is the look tool, and a list of walls copied into it is what scan_walls finds.
    for command in ["look", "scan_look"] {
        let args = json!({"command": command, "params": {"cloud": cloud, "walls": [{"at": [1, 2], "width": 300}]}});
        let r = tools::run(&mut s, &Call { id: "c".into(), name: "execute".into(), args }, Access::Edit, true).unwrap();
        assert!(r["pngBase64"].is_string() && r["proposed"].is_u64(), "{command}: {r}");
        let args = json!({"command": command, "params": {"cloud": cloud}});
        let refused = tools::run(&mut s, &Call { id: "c".into(), name: "execute".into(), args }, Access::Edit, false);
        assert!(refused.unwrap_err().contains("not let"), "{command} without consent");
    }
    // look takes no path.
    let r = tools::run(
        &mut s,
        &Call { id: "c".into(), name: "look".into(), args: json!({"cloud": cloud, "path": "/tmp/x.png", "size": 99_999}) },
        Access::Edit,
        true,
    )
    .unwrap();
    assert!(
        r.get("path").is_none()
            && r["pngBase64"].is_string()
            && r["width"].as_u64().unwrap().max(r["height"].as_u64().unwrap()) <= crate::MAX_LOOK_SIZE
    );
    assert!(!std::path::Path::new("/tmp/x.png").exists());
}

fn with_picture() -> Vec<Msg> {
    let reply = crate::Reply {
        thinking: String::new(),
        text: String::new(),
        calls: vec![Call { id: "c1".into(), name: "look".into(), args: json!({"cloud": 100001}) }],
        raw: Value::Null,
        usage: crate::Usage::default(),
    };
    vec![
        Msg::user("look"),
        Msg::Assistant(reply),
        Msg::Results(vec![Done {
            id: "c1".into(),
            name: "look".into(),
            text: "{\"grid\":1000}".into(),
            error: false,
            image: Some(PNG.into()),
        }]),
    ]
}

#[test]
fn every_provider_sends_a_picture_a_tool_made_in_its_own_form() {
    let h = with_picture();
    let body = |r: crate::net::Request| -> String { r.body };
    let a = body(anthropic::request("claude-sonnet-5-5", KEY, &h));
    assert!(a.contains(r#""type":"image""#) && a.contains(PNG), "Anthropic: inside the tool result");
    let o = body(openai::request("gpt-6-astra", KEY, &h));
    assert!(o.contains(r#""type":"input_image""#) && o.contains(&format!("data:image/png;base64,{PNG}")), "OpenAI: a user's image after");
    let g = body(gemini::request("gemini-3.8-flash", KEY, &h));
    assert!(g.contains(r#""inlineData""#) && g.contains(PNG), "Gemini: inline data beside the response");
    let r = body(openrouter::request("x/y", KEY, &h));
    assert!(r.contains(r#""type":"image_url""#) && r.contains(PNG), "OpenRouter: a user's image after the tool message");
    // Each says which call made it, and a result without a picture sends none.
    for b in [&o, &g, &r] {
        assert!(b.contains("The picture `look` (call c1) made"), "{b}");
    }
    let mut plain = with_picture();
    if let Some(Msg::Results(done)) = plain.last_mut() {
        done[0].image = None;
    }
    assert!(!openrouter::request("x/y", KEY, &plain).body.contains("image_url"));
}

#[test]
fn a_saved_chat_leaves_the_picture_out_and_a_co_work_window_gets_it() {
    let h = with_picture();
    let saved: Vec<Value> = h.iter().map(crate::saved::msg_json).collect();
    assert!(!Value::Array(saved.clone()).to_string().contains(PNG));
    let back: Vec<Msg> = saved.iter().map(|v| crate::saved::msg_from(v).unwrap()).collect();
    assert!(matches!(&back[2], Msg::Results(d) if d[0].image.is_none()));
    let sent = wire::history(&h);
    assert_eq!(wire::history_from(&sent).unwrap(), h, "kept between windows");
    // What another window sends is hostile: a picture that isn't base64, or is too big, refuses the whole.
    for bad in [json!("not base64!"), json!("A".repeat(crate::MAX_LOOK_IMAGE + 1)), json!(7)] {
        let mut v = sent.clone();
        v[2]["done"][0]["png"] = bad;
        assert!(wire::history_from(&v).is_none());
    }
}

#[test]
fn a_local_model_is_asked_on_this_machine_and_nowhere_else() {
    let reply = json!({"choices": [{"message": {"role": "assistant", "content": "hi"}, "finish_reason": "stop"}], "usage": {"prompt_tokens": 3, "completion_tokens": 1}});
    for address in ["http://localhost:11434", "http://localhost:11434/", "http://localhost:11434/v1", "http://127.0.0.1:1234"] {
        let net = Fake::default().reply(200, reply.to_string());
        let r = complete(Provider::Local, &net, "qwen3-vl:30b", address, &[Msg::user("hi")]).unwrap();
        assert_eq!(r.text, "hi");
        let seen = &net.seen()[0];
        assert!(seen.url.ends_with("/v1/chat/completions") && !seen.url.contains("/v1/v1"), "{}", seen.url);
        assert!(seen.body.contains("\"model\":\"qwen3-vl:30b\""));
        assert!(!seen.body.contains(KEY) && seen.headers.iter().all(|(_, v)| !v.contains(KEY)));
    }
    for address in [
        "http://192.168.1.5:11434",
        "https://evil.example",
        "http://localhost.evil.example:11434",
        "http://user@localhost:11434",
        "file:///etc",
    ] {
        let net = Fake::default();
        assert!(complete(Provider::Local, &net, "qwen3-vl:30b", address, &[Msg::user("hi")]).is_err(), "{address}");
        assert!(net.seen().is_empty(), "{address}: nothing sent");
    }
    // A chat on a local model takes its tagged id, as its server names it.
    let reply_once = json!({"choices": [{"message": {"role": "assistant", "content": "hi"}, "finish_reason": "stop"}]});
    let net = Arc::new(Fake::default().reply(200, reply_once.to_string()));
    let mut chat = Chat::new(net.clone());
    (chat.provider, chat.model) = (Provider::Local, "qwen3-vl:30b".into());
    chat.send("hi", "http://localhost:11434");
    drive(&mut chat, &mut Session::new());
    assert_eq!(net.seen().len(), 1, "{:?}", chat.log);
    // Loopback is not one of the five hosts: a remote provider still goes over HTTPS to its own host only.
    assert!(loopback("http://localhost:11434/v1/chat/completions") && loopback("http://127.0.0.1/x") && loopback("http://[::1]:8080/"));
    assert!(!allowed("http://localhost:11434/v1/chat/completions"));
    assert!(!loopback("http://10.0.0.1/") && !loopback("https://api.anthropic.com/"));
}

#[test]
fn grok_is_asked_at_xai_with_the_users_key_and_sees_the_picture_a_tool_made() {
    let history = [
        crate::Msg::User("look".into(), vec![]),
        crate::Msg::Results(vec![crate::Done {
            id: "c1".into(),
            name: "look".into(),
            text: "{}".into(),
            error: false,
            image: Some("iVBOR".into()),
        }]),
    ];
    let request = crate::xai::request("grok-4.7", "xai-key", &history);
    assert_eq!(request.url, "https://api.x.ai/v1/chat/completions");
    assert!(crate::net::allowed(&request.url));
    assert!(request.headers.contains(&("Authorization".into(), "Bearer xai-key".into())));
    let body: Value = serde_json::from_str(&request.body).unwrap();
    assert_eq!(body["model"], "grok-4.7");
    assert!(request.body.contains("data:image/png;base64,iVBOR"));
    assert_eq!(Provider::from_key("xai"), Some(Provider::Xai));
    assert_eq!(Provider::Xai.env(), "XAI_API_KEY");
    // Its replies are Chat Completions', and its errors name it.
    let said = crate::openrouter::parse_as(crate::xai::WHO, 401, r#"{"error": {"message": "bad key"}}"#).unwrap_err();
    assert!(said.starts_with("xAI says HTTP 401"), "{said}");
}

#[test]
fn a_picture_too_big_to_send_comes_back_smaller_and_says_so() {
    let (mut s, id, _dir) = scanned();
    let level = s.model.levels()[0].0;
    let args = json!({"cloud": id, "level": level, "size": 2000});
    let full = tools::run(&mut s, &Call { id: "c".into(), name: "look".into(), args: args.clone() }, Access::Edit, true).unwrap();
    let full_len = full["pngBase64"].as_str().unwrap().len();
    // Under a cap that picture is over, the same look is drawn smaller until it fits, and the reply says it was.
    let cap = full_len / 2;
    let small = tools::look_capped(&mut s, &args, Access::Edit, cap).unwrap();
    assert!(small["pngBase64"].as_str().unwrap().len() <= cap, "{}", small["width"]);
    assert!(small["width"].as_u64().unwrap() < full["width"].as_u64().unwrap(), "{small:?}");
    assert!(small["note"].as_str().unwrap().contains("smaller"), "{}", small["note"]);
    // One no size fits is refused as before.
    assert!(tools::look_capped(&mut s, &args, Access::Edit, 10).is_err());
}

#[test]
fn a_local_model_that_writes_its_tool_call_as_text_has_it_run() {
    // Qwen through Ollama sometimes writes the call in its words, the reasoning or the answer, and sends no `tool_calls`.
    for (content, reasoning) in [
        ("", "{\"name\": \"look\", \"arguments\": {\"cloud\": 7, \"level\": 8, \"walls\": true}}\n</tool_call>"),
        (
            "I'll look first.\n<tool_call>\n{\"name\": \"look\", \"arguments\": {\"cloud\": 7, \"level\": 8, \"walls\": true}}\n</tool_call>",
            "",
        ),
    ] {
        let body =
            json!({"choices": [{"message": {"role": "assistant", "content": content, "reasoning": reasoning}, "finish_reason": "stop"}],
            "usage": {"prompt_tokens": 1, "completion_tokens": 1}})
            .to_string();
        let r = crate::local::parse(200, &body).unwrap();
        assert_eq!(r.calls.len(), 1, "{content:?} {reasoning:?}");
        assert_eq!((r.calls[0].name.as_str(), &r.calls[0].args), ("look", &json!({"cloud": 7, "level": 8, "walls": true})));
        // The message goes back with the call in it, so the tool's result answers a call the server knows.
        assert_eq!(r.raw["tool_calls"][0]["id"].as_str(), Some(r.calls[0].id.as_str()), "{}", r.raw);
        assert_eq!(r.raw["tool_calls"][0]["function"]["name"], "look");
    }
    // A tool it doesn't have, or words that only mention one, are words.
    for content in ["{\"name\": \"rm\", \"arguments\": {}}", "the look tool takes a name and arguments"] {
        let body = json!({"choices": [{"message": {"role": "assistant", "content": content}, "finish_reason": "stop"}]}).to_string();
        assert!(crate::local::parse(200, &body).unwrap().calls.is_empty(), "{content}");
    }
}
