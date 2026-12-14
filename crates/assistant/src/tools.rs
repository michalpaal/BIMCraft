//! The tools the model is offered: the MCP server's reading and editing ones, run on the window's session through the same
//! [`bridge::run`] that answers an agent connected to the window, so they follow its rules (a project is never replaced, and a
//! window that lets agents only read lets the assistant only read). On top of that: no command that reads or writes a file (a
//! model steered by a note inside the project must not be able to write the user's disk), no picture but `look`'s, a scan seen
//! as the user allowed (`pictures`), and every answer is capped at [`MAX_RESULT`].

use bimcraft_core::bridge::{self, Access, Request};
use bimcraft_core::engine::{Session, find, touches_files};
use serde_json::{Value, json};

use crate::{Call, MAX_LOOK_IMAGE, MAX_LOOK_SIZE, MAX_RESULT, MAX_TODO_TEXT, MAX_TODOS, clip};

/// The tool that shows the model a picture of a scan.
pub const LOOK: &str = "look";

/// The tool that writes the checklist the user watches. It changes no part of the project: the chat keeps what it says.
pub const TODO: &str = "todo_write";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Pending,
    InProgress,
    Completed,
}

/// One step of the model's checklist.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Todo {
    pub content: String,
    pub status: Status,
}

/// The checklist a `todo_write` call writes, whole (each call replaces the list). `Err` is what the model is told.
pub fn todos(args: &Value) -> Result<Vec<Todo>, String> {
    let list = args.get("todos").and_then(Value::as_array).ok_or("`todo_write` needs `todos`, an array of {content, status}")?;
    if list.len() > MAX_TODOS {
        return Err(format!("a checklist has at most {MAX_TODOS} items: keep the steps that matter"));
    }
    list.iter()
        .map(|item| {
            let content =
                item["content"].as_str().map(str::trim).filter(|c| !c.is_empty()).ok_or("each item needs a `content`, some text")?;
            let status = match item["status"].as_str() {
                Some("pending") => Status::Pending,
                Some("in_progress") => Status::InProgress,
                Some("completed") => Status::Completed,
                _ => return Err("each item's `status` is pending, in_progress or completed".to_string()),
            };
            Ok(Todo { content: clip(content, MAX_TODO_TEXT), status })
        })
        .collect()
}

pub struct Tool {
    pub name: &'static str,
    pub about: &'static str,
    /// JSON Schema of its arguments: plain types only, so all three providers take it.
    pub schema: Value,
}

pub fn all() -> Vec<Tool> {
    vec![
        Tool {
            name: "execute",
            about: "Run a BIMCraft command with JSON params, e.g. wall {points: [[0,0],[5000,0]]}, door {at: [2500, 0]}, room {point: [x, y], name}, \
                    modify {id, ...fields}, delete {ids}. list_commands shows every command with its parameters. A command that fails changes nothing.",
            schema: json!({"type": "object", "properties": {
                "command": {"type": "string", "description": "a command id such as wall, or its shortcut"},
                "params": {"type": "object", "description": "the command's parameters, as JSON"},
            }, "required": ["command"]}),
        },
        Tool {
            name: "list_commands",
            about: "The commands with their id, label, shortcut and parameters. Pass a filter (part of an id, label or shortcut): the whole list is long.",
            schema: json!({"type": "object", "properties": {"filter": {"type": "string", "description": "part of an id, label or shortcut"}}}),
        },
        Tool {
            name: "inspect_model",
            about: "The project at a glance: levels, element counts, types, warnings and undo history.",
            schema: json!({"type": "object", "properties": {}}),
        },
        Tool {
            name: "query_elements",
            about: "Elements with their six-digit id and their guid, their fields and derived values (wall length and height, room area, door position). \
                    Filter by category, level, a field of the category's schedule, the element they are hosted in, or the room a component stands in; page with limit and offset.",
            schema: json!({"type": "object", "properties": {
                "category": {"type": "string", "description": "such as wall, door, window, room, floor"},
                "level": {"type": "string", "description": "a level's name"},
                "field": {"type": "string", "description": "a field the category's schedule has: Type, Mark, a project parameter"},
                "value": {"type": ["string", "number", "boolean"], "description": "the value the field holds: text, a number (mm, m² for an area), true or false; \"\" for text with none"},
                "host": {"type": ["string", "number"], "description": "an element's id or GUID: the doors, windows, components, bars or railings hosted in it"},
                "room": {"type": ["string", "number"], "description": "a room's id or GUID: the components that stand in it"},
                "limit": {"type": "integer", "description": "at most this many (50 by default, 200 at most)"},
                "offset": {"type": "integer", "description": "skip this many"},
            }}),
        },
        Tool {
            name: LOOK,
            about: "See a point cloud as a picture: a plan of the scan cut through a band over a level, seen from above, with `walls: true` \
                    the walls scan_walls finds drawn over it with their keys; or with `section` a vertical cut across it that shows heights \
                    (floors, ceilings, vaults, sills). The reply's legend says what the colours mean; its grid is labelled in mm. Call this \
                    tool itself, not through execute. Only when the user has let the assistant look at pictures in its settings.",
            schema: json!({"type": "object", "properties": {
                "cloud": {"type": "integer", "description": "the point cloud's id"},
                "level": {"type": ["string", "integer"], "description": "for a plan: the level's id or name"},
                "band": {"type": "array", "items": {"type": "number"}, "description": "for a plan: [lo, hi] mm over the level (800, 1600)"},
                "box": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}, "description": "for a plan: [[x, y], [x, y]] mm, the part to look at (the whole scan)"},
                "walls": {"type": "boolean", "description": "for a plan: true draws the walls scan_walls finds on the level, with their keys"},
                "section": {"type": "object", "description": "a section instead of a plan: {from: [x, y], to: [x, y], depth: mm each side (200)}, across rooms inside the plan's box; it shows the scan's whole height \
                    unless heights: [lo, hi] elevations narrow it, so leave heights out to see floors, ceilings and vaults"},
                "colour": {"type": "string", "enum": ["height", "intensity", "density"], "description": "what the points' colours say (height)"},
                "size": {"type": "integer", "description": "the picture's longer side, px (1200, 1600 at most)"},
            }, "required": ["cloud"]}),
        },
        Tool {
            name: TODO,
            about: "Show the user your checklist for a request of three or more steps: the whole list each time, with exactly one item in_progress. \
                    Call it again as each step finishes. It changes nothing in the project.",
            schema: json!({"type": "object", "properties": {
                "todos": {"type": "array", "description": "every step, in order", "items": {"type": "object", "properties": {
                    "content": {"type": "string", "description": "the step, short and imperative"},
                    "status": {"type": "string", "enum": ["pending", "in_progress", "completed"]},
                }, "required": ["content", "status"]}},
            }, "required": ["todos"]}),
        },
    ]
}

/// A tool's result as text for the model: compact JSON within [`MAX_RESULT`] bytes. An object too long loses its biggest members
/// first, each said to be left out, so what is small and says the most (the counts, a short list) still goes; then the text is cut,
/// saying how much was.
pub fn to_text(v: &Value) -> String {
    let mut text = v.to_string();
    if text.len() <= MAX_RESULT {
        return text;
    }
    if let Value::Object(map) = v {
        let mut map = map.clone();
        let mut sizes: Vec<(String, usize)> = map.iter().map(|(k, v)| (k.clone(), v.to_string().len())).collect();
        sizes.sort_by_key(|a| std::cmp::Reverse(a.1));
        for (key, size) in sizes {
            if text.len() <= MAX_RESULT || size < 200 {
                break;
            }
            map.insert(key, json!(format!("[{size} bytes left out: too long to send; ask for less, with a filter or a box]")));
            text = Value::Object(map.clone()).to_string();
        }
        if text.len() <= MAX_RESULT {
            return text;
        }
    }
    let mut cut = MAX_RESULT;
    while !text.is_char_boundary(cut) {
        cut -= 1;
    }
    format!("{}… [{} more bytes left out: ask for less, with a filter, a category or a limit]", &text[..cut], text.len() - cut)
}

/// The look tool, its picture held to `cap` bytes of base64: one over it is drawn again at two thirds the size, down to the
/// smallest, and the reply's `note` says so (a dense part of a scan in a small box makes a big PNG).
pub(crate) fn look_capped(session: &mut Session, args: &Value, access: Access, cap: usize) -> Result<Value, String> {
    let mut params = serde_json::Map::new();
    for key in ["cloud", "level", "band", "box", "walls", "section", "colour"] {
        // A list of walls a model copied may be cut short or be columns: what scan_walls finds is drawn instead.
        if key == "walls" && args.get(key).is_some_and(Value::is_array) {
            params.insert(key.into(), json!(true));
            continue;
        }
        if let Some(v) = args.get(key).filter(|v| !v.is_null()) {
            params.insert(key.into(), v.clone());
        }
    }
    let asked = args.get("size").and_then(Value::as_u64).unwrap_or(1200).clamp(MIN_LOOK_SIZE, MAX_LOOK_SIZE);
    let mut size = asked;
    loop {
        params.insert("size".into(), json!(size));
        let mut v = exec(session, "scan_look", Value::Object(params.clone()), access)?;
        match v["pngBase64"].as_str() {
            Some(png) if png.len() <= cap => {
                if size < asked {
                    let said = v["note"].as_str().map(|n| format!("{n}; ")).unwrap_or_default();
                    v["note"] = json!(format!("{said}drawn smaller, {size} px for {asked}, to be small enough to send"));
                }
                return Ok(v);
            }
            Some(_) if size > MIN_LOOK_SIZE => size = (size * 2 / 3).max(MIN_LOOK_SIZE),
            Some(_) => return Err("that picture is too big to send even small: ask for a smaller box".into()),
            None => return Err("scan_look gave no picture".into()),
        }
    }
}

/// The smallest picture the look tool draws, px.
const MIN_LOOK_SIZE: u64 = 200;

fn exec(session: &mut Session, command: &str, params: Value, access: Access) -> Result<Value, String> {
    bridge::run(session, &Request::Execute { command: command.into(), params, read_only: false }, access)
}

/// Runs a call on the session; `pictures`, whether the user lets the model look at pictures of a scan. `Err` is what the model
/// is told went wrong.
pub fn run(session: &mut Session, call: &Call, access: Access, pictures: bool) -> Result<Value, String> {
    let args = match &call.args {
        Value::Object(_) => call.args.clone(),
        Value::Null => json!({}),
        _ => return Err(format!("the arguments of `{}` must be a JSON object", call.name)),
    };
    match call.name.as_str() {
        "execute" => {
            let command = args["command"].as_str().ok_or("`execute` needs a `command`, a string")?;
            let params = match args.get("params") {
                None | Some(Value::Null) => json!({}),
                Some(p @ Value::Object(_)) => p.clone(),
                // Gemini declares the free-form object as text.
                Some(Value::String(s)) => serde_json::from_str(s).ok().filter(Value::is_object).ok_or("`params` is a JSON object")?,
                Some(_) => return Err("`params` is a JSON object".into()),
            };
            // A model that asks for `look` through execute (small ones do) gets the tool it meant.
            if matches!(command, "look" | "scan_look") {
                let mut args = params;
                if args.get("walls").is_some_and(Value::is_array) {
                    // A list it copied, maybe cut short: what scan_walls finds is drawn instead.
                    args["walls"] = json!(true);
                }
                return run(session, &Call { id: call.id.clone(), name: LOOK.into(), args }, access, pictures);
            }
            if let Some(c) = find(command) {
                if c.id == "render" {
                    return Err("the assistant cannot look at pictures: query_elements and inspect_model say what is there".into());
                }
                if c.id == "scan_look" {
                    return Err("use the look tool for a picture of a scan".into());
                }
                if touches_files(c, &params).is_some() {
                    return Err(format!(
                        "`{}` with those params reads or writes a file, which the assistant never does: the user opens, saves and exports from the File menu",
                        c.id
                    ));
                }
            }
            exec(session, command, params, access)
        }
        "list_commands" => {
            let filter = args["filter"].as_str().map(str::to_ascii_lowercase).unwrap_or_default();
            let has = |v: &Value| v.as_str().is_some_and(|t| t.to_ascii_lowercase().contains(&filter));
            let all = bridge::run(session, &Request::Catalog, access)?;
            Ok(all
                .as_array()
                .map(|cmds| {
                    cmds.iter()
                        .filter(|c| has(&c["id"]) || has(&c["label"]) || c["aliases"].as_array().is_some_and(|a| a.iter().any(has)))
                        .cloned()
                        .collect()
                })
                .unwrap_or_default())
        }
        "inspect_model" => exec(session, "inspect", json!({}), access),
        "query_elements" => {
            let mut params = serde_json::Map::new();
            for key in ["category", "level", "field", "value", "host", "room", "offset"] {
                if let Some(v) = args.get(key).filter(|v| !v.is_null()) {
                    params.insert(key.into(), v.clone());
                }
            }
            let limit = args.get("limit").and_then(Value::as_u64).unwrap_or(50).clamp(1, 200);
            params.insert("limit".into(), json!(limit));
            exec(session, "elements", Value::Object(params), access)
        }
        LOOK => {
            if !pictures {
                return Err("the user has not let the assistant look at pictures: they can allow it in the assistant's settings. \
                            scan_walls' confidence and reasons say what each proposal rests on"
                    .into());
            }
            look_capped(session, &args, access, MAX_LOOK_IMAGE)
        }
        TODO => todos(&args).map(|_| json!("checklist shown")),
        other => {
            Err(format!("unknown tool `{}`: execute, list_commands, inspect_model, query_elements, look or todo_write", clip(other, 40)))
        }
    }
}
