//! What two readings of the link errors of one camera say.
use basler_framegrabber::{Error, LinkErrors};

/// With every error of both readings, because one of them can say that the camera was left with
/// a changed setting. The second reading can be missing.
pub fn link_error_rise(
    channel: u32,
    before: Result<LinkErrors, Error>,
    after: Option<Result<LinkErrors, Error>>,
) -> String {
    let rise = match (&before, &after) {
        (Ok(before), Some(Ok(after))) => after.since(before).to_string(),
        (_, None) => "unknown, because they were not read again".into(),
        _ => "unknown, because a reading failed".into(),
    };
    let mut line =
        format!("DMA {channel}: errors of the link that the camera counted meanwhile: {rise}");
    for (name, reading) in [("first", Some(before)), ("second", after)] {
        let errors = match reading {
            Some(Ok(reading)) => {
                let counts = reading.counts().iter();
                counts
                    .filter_map(|count| count.count.clone().err())
                    .collect()
            }
            Some(Err(error)) => vec![error],
            None => vec![],
        };
        for error in errors {
            line += &format!("; {name} reading: {error}");
        }
    }
    line
}
