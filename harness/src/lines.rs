//! Reads lines of limited length. The limit is ours: the spec sets none, but input must
//! not be able to make memory grow without bound (spec p. 3).

use std::io::{self, BufRead, Read};

#[derive(Debug, PartialEq, Eq)]
pub enum Line {
    /// The line is in the buffer, without its newline.
    Complete,
    /// The line was over the limit and has been discarded.
    TooLong,
    /// There is no more input.
    End,
}

/// Reads the next line into `buffer`, which never holds more than `max_len + 1` bytes.
pub fn read(input: &mut impl BufRead, buffer: &mut Vec<u8>, max_len: usize) -> io::Result<Line> {
    buffer.clear();
    let limit = max_len as u64 + 1; // room for the newline
    input.by_ref().take(limit).read_until(b'\n', buffer)?;

    if buffer.is_empty() {
        return Ok(Line::End);
    }
    if buffer.ends_with(b"\n") {
        buffer.pop();
    } else if buffer.len() > max_len {
        input.skip_until(b'\n')?;
        return Ok(Line::TooLong);
    }
    Ok(Line::Complete) // the last line may have no newline
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Reads all lines with a limit of 4 bytes.
    fn read_all(mut input: &[u8]) -> Vec<Result<Vec<u8>, ()>> {
        let mut lines = Vec::new();
        let mut buffer = Vec::new();
        loop {
            match read(&mut input, &mut buffer, 4).unwrap() {
                Line::Complete => lines.push(Ok(buffer.clone())),
                Line::TooLong => lines.push(Err(())),
                Line::End => return lines,
            }
        }
    }

    #[test]
    fn limit_is_inclusive_and_the_next_line_survives() {
        assert_eq!(
            read_all(b"1234\n12345\n123456789\nab\n"),
            [Ok(b"1234".to_vec()), Err(()), Err(()), Ok(b"ab".to_vec())]
        );
    }

    #[test]
    fn empty_lines_and_a_missing_last_newline() {
        assert_eq!(read_all(b""), []);
        assert_eq!(read_all(b"\nab"), [Ok(vec![]), Ok(b"ab".to_vec())]);
        assert_eq!(read_all(b"12345"), [Err(())]);
    }
}
