//! A model served on this machine behind the OpenAI-shaped Chat Completions API: Ollama (`http://localhost:11434`), LM Studio
//! (`http://localhost:1234`), llama.cpp's server. The conversation is OpenRouter's ([`openrouter::body`]); what differs is where it
//! goes: the address the user gave in place of a key, which must be on this machine ([`net::loopback`]), so a note in the project
//! can't point the assistant at another one. Such a server checks no key, and is sent none.

use serde_json::{Value, json};

use crate::net::{self, Request};
use crate::{Call, Msg, Reply, openrouter, tools};

pub(crate) const WHO: &str = "The local model";

/// The request to the server at `address` (`http://localhost:11434`, with `/v1` or without).
pub fn request(address: &str, model: &str, history: &[Msg]) -> Result<Request, String> {
    let base = address.trim().trim_end_matches('/');
    let base = base.strip_suffix("/v1").unwrap_or(base);
    let url = format!("{base}/v1/chat/completions");
    if !net::loopback(&url) {
        return Err(
            "a local model's address is a server on this machine: http://localhost:11434 for Ollama, http://localhost:1234 for LM Studio"
                .into(),
        );
    }
    Ok(Request { url, headers: vec![("Authorization".into(), "Bearer local".into())], body: openrouter::body(model, history).to_string() })
}

/// A reply from the server, as OpenRouter's are read; but a small model (Qwen through Ollama) sometimes writes its tool call in its
/// words, `{"name": …, "arguments": {…}}` in the reasoning or the answer, in `<tool_call>` tags or not, and sends no `tool_calls`.
/// One naming a tool the assistant has is run as a call, and the message goes back holding it, so its result answers a call the
/// server knows.
pub fn parse(status: u16, body: &str) -> Result<Reply, String> {
    let mut reply = openrouter::parse_as(WHO, status, body)?;
    if !reply.calls.is_empty() {
        return Ok(reply);
    }
    let names: Vec<&str> = tools::all().iter().map(|t| t.name).collect();
    let found = [&reply.text, &reply.thinking].into_iter().find_map(|t| written_call(t, &names));
    if let Some((name, args)) = found {
        let id = "call_written_0".to_string();
        reply.raw["tool_calls"] = json!([{"id": id, "type": "function", "function": {"name": name, "arguments": args.to_string()}}]);
        reply.calls.push(Call { id, name, args });
    }
    Ok(reply)
}

/// The first JSON object in `text` that names one of `names` and gives its arguments as an object.
fn written_call(text: &str, names: &[&str]) -> Option<(String, Value)> {
    text.match_indices('{').find_map(|(at, _)| {
        let v: Value = serde_json::Deserializer::from_str(&text[at..]).into_iter::<Value>().next()?.ok()?;
        let name = v["name"].as_str().filter(|n| names.contains(n))?;
        v["arguments"].is_object().then(|| (name.to_string(), v["arguments"].clone()))
    })
}
