//! xAI's Grok, behind the OpenAI-shaped Chat Completions API at `api.x.ai`: the conversation is OpenRouter's ([`openrouter::body`]),
//! sent with the user's xAI key.

use crate::net::Request;
use crate::{Msg, openrouter};

pub(crate) const WHO: &str = "xAI";
const URL: &str = "https://api.x.ai/v1/chat/completions";

/// The request for `model` (`grok-4.7`) with the user's key.
pub fn request(model: &str, key: &str, history: &[Msg]) -> Request {
    Request {
        url: URL.into(),
        headers: vec![("Authorization".into(), format!("Bearer {key}"))],
        body: openrouter::body(model, history).to_string(),
    }
}
