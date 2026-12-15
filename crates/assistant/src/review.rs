//! The Scan to Model window's Check with the Assistant: what the model is asked of the walls `scan_walls` proposed on a level, and
//! its verdict read back from its last answer. The prompt is the one the models were measured with
//! ([scan to model](../../../docs/areas/scan-to-model.md#what-the-models-made-of-it-december-2026)); the verdict is a JSON object
//! at the answer's end, which a model may put in a code fence or after words, and may write keys in as strings.

use serde_json::Value;

/// What the model said of the proposals, by key, and where it saw a wall no proposal lies on.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct WallVerdict {
    pub real: Vec<u64>,
    pub not: Vec<u64>,
    pub unsure: Vec<u64>,
    pub missed: Vec<[[f64; 2]; 2]>,
}

/// The most of a verdict read: keys in each list, walls missed.
const MOST: usize = 10_000;

/// The message that asks the model to sort the walls proposed on `level` (named `level_name`) from the scan `cloud`: it looks
/// at the storey, at each quarter and across it, and ends with the verdict [`walls_verdict`] reads.
pub fn walls_prompt(cloud: u64, level: u64, level_name: &str) -> String {
    let name: String = level_name.chars().filter(|c| !c.is_control()).take(80).collect();
    format!(
        "The Scan to Model window found walls in the point cloud (element {cloud}) on the storey on level {level} ({name}). \
         Check them, but build nothing:\n\
         1) call the look tool with {{cloud: {cloud}, level: {level}, walls: true}}. Its reply lists the walls the picture shows \
         (key, ends, thickness, faces, confidence); its `box` is the storey's extent;\n\
         2) go over the storey part by part: split that box into four quarters and look at each with `box` and walls: true (a \
         crowded quarter in smaller boxes still). Each reply lists the walls in that box with their reasons. Look once with a \
         section across the building (from one outer wall to the other) to see the heights. One call at a time: wait for each \
         picture before the next;\n\
         3) a proposal with `slant` is an attic's wall under the roof: upright from `bottom` to `bend` (a knee wall), then leaning \
         `slant` degrees into the room up to `top`, where a ceiling meets it. Look at it once with a section across it, square to \
         it through its middle, from a metre behind its line to three metres into the room on its right, heights from the floor \
         to a metre over its top. It is a wall when the section shows that bent face with the roof behind it; it is not when it \
         is the roof's own underside, a brace or a rafter, or a stored board;\n\
         4) the first reply lists `unexplained`: places where faces were scanned that no proposal explains, where the \
         finder fell short (an odd corner, a thick old wall, a wall behind clutter). Look at each, eight at most, with its \
         `box` and walls: true, and a section across what you see when the plan can't tell. A face along a wall's line, \
         unbroken over a metre or more and standing on the floor, is a missed wall: give it in `missed`, its ends read off \
         the picture's grid as closely as you can (the scan places it from there, within 700 mm); shelves, furniture, \
         stored boards and a roof's timbers are not;\n\
         5) sort every proposed wall by key, from what the pictures show where it lies and from its faces, thickness and \
         reasons, as the legend says. Use \"unsure\" only when the picture really can't tell.\n\
         End your reply with one JSON object, nothing after it:\n\
         {{\"real\": [keys of proposals that are walls], \"not\": [keys that are not walls], \"unsure\": [keys you cannot tell], \
         \"missed\": [{{\"from\": [x, y], \"to\": [x, y]}} for each wall no proposal lies on; a bent one also with \"bend\" and \
         \"slant\" as a proposal gives them]}}\n\
         Put every key in one of the three lists."
    )
}

/// The verdict at the end of `answer`: the last JSON object in it that has `real`, its keys numbers or digits; none when it
/// gave none.
pub fn walls_verdict(answer: &str) -> Option<WallVerdict> {
    // From the end: the last verdict's brace is after an earlier draft's, and its inner objects lack `real`.
    let v = answer.rmatch_indices('{').filter_map(|(at, _)| object_at(&answer[at..])).find(|v| v.get("real").is_some())?;
    let keys = |name: &str| -> Vec<u64> {
        let mut k: Vec<u64> = v[name]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|k| k.as_u64().or_else(|| k.as_str().and_then(|s| s.trim().trim_start_matches('#').parse().ok())))
            .take(MOST)
            .collect();
        k.sort_unstable();
        k.dedup();
        k
    };
    let point = |p: &Value| -> Option<[f64; 2]> {
        let (x, y) = (p.get(0)?.as_f64()?, p.get(1)?.as_f64()?);
        (x.is_finite() && y.is_finite()).then_some([x, y])
    };
    let missed =
        v["missed"].as_array().into_iter().flatten().filter_map(|m| Some([point(&m["from"])?, point(&m["to"])?])).take(MOST).collect();
    Some(WallVerdict { real: keys("real"), not: keys("not"), unsure: keys("unsure"), missed })
}

/// The JSON object `text` begins with, if it begins with one.
fn object_at(text: &str) -> Option<Value> {
    serde_json::Deserializer::from_str(text).into_iter::<Value>().next()?.ok().filter(Value::is_object)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;

    #[test]
    fn the_prompt_names_the_scan_and_the_level_and_asks_for_the_verdict_it_reads() {
        let p = walls_prompt(100002, 100003, "Level 3\n");
        assert!(p.contains("element 100002") && p.contains("level 100003 (Level 3)"), "{p}");
        assert!(p.contains("{cloud: 100002, level: 100003, walls: true}") && p.contains("\"missed\""), "{p}");
        assert!(p.contains("`slant`") && p.contains("section across it"), "{p}");
        assert!(p.contains("`unexplained`") && p.contains("`missed`"), "{p}");
    }

    #[test]
    fn the_verdict_is_the_last_object_with_real_in_words_or_a_fence_keys_as_numbers_or_strings() {
        let answer = "I looked at {\"box\": [1, 2]} and the quarters.\n```json\n{\"real\": [3, \"1\", \"#2\", 3], \"not\": [\"7\"], \
                      \"unsure\": [9], \"missed\": [{\"from\": [0, 0], \"to\": [4000.5, 0]}, {\"from\": [1]}]}\n```";
        let v = walls_verdict(answer).unwrap();
        assert_eq!(v, WallVerdict { real: vec![1, 2, 3], not: vec![7], unsure: vec![9], missed: vec![[[0.0, 0.0], [4000.5, 0.0]]] });
        // An earlier draft is not the verdict: the last one is.
        let twice = "{\"real\": [1]} then on second look {\"real\": [2], \"not\": [1]}";
        assert_eq!(walls_verdict(twice).unwrap().real, vec![2]);
        // None given, or broken.
        assert_eq!(walls_verdict("All walls look real."), None);
        assert_eq!(walls_verdict("{\"real\": [1, 2"), None);
    }
}
