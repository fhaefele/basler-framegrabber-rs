/// Receives the images of channel 0 and 1 that have the same number, or `None` if one did
/// not come in time. An image that waits for its partner stays in `held` for the next call,
/// and its channel cannot stop until then.
///
/// If the channels were not started together, no image has a partner. Then this returns an
/// error and holds no image, so both channels can be stopped and started again.
pub fn receive_pair<'a>(
    board: &'a Board,
    held: &mut [Option<Image<'a>>; 2],
) -> Result<Option<[Image<'a>; 2]>, Box<dyn std::error::Error>> {
    let deadline = Instant::now() + Duration::from_millis(100);
    loop {
        for channel in [0, 1] {
            if held[channel].is_none() {
                match board.wait_image(channel as u32, deadline)? {
                    Wait::Image(image) => held[channel] = Some(image),
                    Wait::TimedOut => return Ok(None),
                    // Without the image, the other channel can stop as well.
                    Wait::Stopped => {
                        *held = [None, None];
                        return Ok(None);
                    }
                }
            }
        }
        let [Some(left), Some(right)] = std::mem::take(held) else {
            unreachable!("both were received")
        };
        let (first, second) = (left.frame(), right.frame());
        if first.session != second.session {
            return Err("both channels must be started together, before the first pulse".into());
        }
        match first.number.cmp(&second.number) {
            Ordering::Equal => return Ok(Some([left, right])),
            // The partner of the older image is missing, so it is dropped.
            Ordering::Less => held[1] = Some(right),
            Ordering::Greater => held[0] = Some(left),
        }
    }
}
