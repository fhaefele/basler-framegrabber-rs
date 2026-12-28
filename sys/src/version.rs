// Shared by the sys build script and the runtime check before board access.

/// Whether the SDK release meets the minimum for camera operation.
///
/// Accept the release alone or with Basler's numeric build and optional
/// hexadecimal revision, as returned by `Fg_getSWVersion`.
pub fn supports_sdk(version: &str) -> bool {
    let mut fields = version.split('.');
    let release = [(); 3].map(|_| fields.next().and_then(number));
    let [Some(major), Some(minor), Some(patch)] = release else {
        return false;
    };
    if let Some(build) = fields.next() {
        let build = match build.split_once('-') {
            Some((build, revision))
                if !revision.is_empty() && revision.bytes().all(|b| b.is_ascii_hexdigit()) =>
            {
                build
            }
            Some(_) => return false,
            None => build,
        };
        if number(build).is_none() || fields.next().is_some() {
            return false;
        }
    }
    (major, minor, patch) >= (5, 11, 10)
}

fn number(field: &str) -> Option<u32> {
    if !field.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    field.parse().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compares_releases_numerically_and_checks_the_whole_version() {
        for version in [
            "5.11.10",
            "5.11.10.81396",
            "5.11.10.81396-b816d1532",
            "5.11.100",
            "5.12.0.0",
            "6.0.0",
        ] {
            assert!(supports_sdk(version), "{version}");
        }
        for version in [
            "5.10.100",
            "5.11.9.99999",
            "5.11.5.78961-deadbeef",
            "5.11",
            "5.11.+10",
            "5.11.10.",
            "5.11.10-rc1",
            "5.11.10.1-",
            "5.11.10.1.2",
            "6.0.x",
            "unknown",
        ] {
            assert!(!supports_sdk(version), "{version}");
        }
    }
}
