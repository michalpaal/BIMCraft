//! A model served on this machine behind the OpenAI-shaped Chat Completions API: Ollama (`http://localhost:11434`), LM Studio
//! (`http://localhost:1234`), llama.cpp's server. The conversation is OpenRouter's ([`openrouter::body`]); what differs is where it
//! goes: the address the user gave in place of a key, which must be on this machine ([`net::loopback`]), so a note in the project
//! can't point the assistant at another one. Such a server checks no key, and is sent none.

use crate::net::{self, Request};
use crate::{Msg, openrouter};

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
