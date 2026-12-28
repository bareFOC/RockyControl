//! Fixed-capacity `#![no_std]` observation history ring buffer (zero heap).
//!
//! Stores up to `MAX_FRAMES` observation vectors of width `FRAME_DIM` and
//! flattens them in chronological oldest-to-newest order for stacked-observation
//! policies.
//!
//! # Padding Policy
//!
//! When fewer than `MAX_FRAMES` frames have been pushed since [`Self::new`] or
//! [`Self::reset`], the oldest slots are **zero-padded** so the most recent
//! frame always sits at the end of the flattened slice:
//!
//! ```text
//! out = [0..0, ..., 0..0, frame_0, frame_1, ..., frame_{len-1}]
//!        \__ MAX - len __/
//! ```

/// Zero-heap ring buffer holding up to `MAX_FRAMES` frames of `FRAME_DIM` floats.
#[derive(Clone, Debug)]
pub struct ObsHistory<const FRAME_DIM: usize, const MAX_FRAMES: usize> {
    frames: [[f32; FRAME_DIM]; MAX_FRAMES],
    head: usize,
    count: usize,
}

impl<const FRAME_DIM: usize, const MAX_FRAMES: usize> Default
    for ObsHistory<FRAME_DIM, MAX_FRAMES>
{
    fn default() -> Self {
        Self::new()
    }
}

impl<const FRAME_DIM: usize, const MAX_FRAMES: usize> ObsHistory<FRAME_DIM, MAX_FRAMES> {
    /// Creates an empty history buffer with all slots zeroed.
    pub const fn new() -> Self {
        Self {
            frames: [[0.0_f32; FRAME_DIM]; MAX_FRAMES],
            head: 0,
            count: 0,
        }
    }

    /// Clears all stored frames and resets the write cursor.
    pub fn reset(&mut self) {
        self.frames = [[0.0_f32; FRAME_DIM]; MAX_FRAMES];
        self.head = 0;
        self.count = 0;
    }

    /// Number of valid frames currently stored (`0..=MAX_FRAMES`).
    #[inline]
    pub const fn len(&self) -> usize {
        self.count
    }

    /// Returns `true` when no frames have been pushed.
    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Returns `true` when the ring buffer holds `MAX_FRAMES` frames.
    #[inline]
    pub const fn is_full(&self) -> bool {
        self.count == MAX_FRAMES
    }

    /// Maximum number of frames retained by this buffer.
    #[inline]
    pub const fn capacity(&self) -> usize {
        MAX_FRAMES
    }

    /// Pushes one observation frame into the ring buffer, overwriting the oldest
    /// frame when full.
    ///
    /// If `frame.len() < FRAME_DIM`, trailing elements are zero-filled.
    /// If `frame.len() > FRAME_DIM`, extra elements are ignored.
    pub fn push(&mut self, frame: &[f32]) {
        if MAX_FRAMES == 0 {
            return;
        }
        let dst = &mut self.frames[self.head];
        let copy_len = if frame.len() < FRAME_DIM {
            frame.len()
        } else {
            FRAME_DIM
        };
        dst[..copy_len].copy_from_slice(&frame[..copy_len]);
        if copy_len < FRAME_DIM {
            dst[copy_len..].fill(0.0_f32);
        }
        self.head = (self.head + 1) % MAX_FRAMES;
        if self.count < MAX_FRAMES {
            self.count += 1;
        }
    }

    /// Flattens the buffer into `out` in chronological oldest-to-newest order.
    ///
    /// Unfilled oldest slots (when `self.len() < MAX_FRAMES`) are zero-padded.
    /// Writes at most `out.len()` elements without panicking on short slices.
    pub fn flatten_oldest_first(&self, out: &mut [f32]) {
        if MAX_FRAMES == 0 || FRAME_DIM == 0 || out.is_empty() {
            return;
        }
        let pad_frames = MAX_FRAMES - self.count;
        let pad_elems = pad_frames * FRAME_DIM;
        let zero_end = if pad_elems < out.len() {
            pad_elems
        } else {
            out.len()
        };
        out[..zero_end].fill(0.0_f32);

        if zero_end >= out.len() || self.count == 0 {
            return;
        }

        let start = if self.count < MAX_FRAMES {
            0
        } else {
            self.head
        };
        let mut out_off = zero_end;
        for i in 0..self.count {
            if out_off >= out.len() {
                break;
            }
            let ring_idx = (start + i) % MAX_FRAMES;
            let remaining = out.len() - out_off;
            let n = if remaining < FRAME_DIM {
                remaining
            } else {
                FRAME_DIM
            };
            out[out_off..out_off + n].copy_from_slice(&self.frames[ring_idx][..n]);
            out_off += n;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_and_partial_history_zero_pads_oldest() {
        let mut hist: ObsHistory<3, 4> = ObsHistory::new();
        assert_eq!(hist.len(), 0);
        assert!(hist.is_empty());
        assert!(!hist.is_full());
        assert_eq!(hist.capacity(), 4);

        let mut out = [99.0_f32; 12];
        hist.flatten_oldest_first(&mut out);
        assert_eq!(out, [0.0_f32; 12]);

        hist.push(&[1.0, 2.0, 3.0]);
        hist.push(&[4.0, 5.0]); // trailing slot zero-filled
        assert_eq!(hist.len(), 2);
        assert!(!hist.is_empty());
        assert!(!hist.is_full());

        hist.flatten_oldest_first(&mut out);
        assert_eq!(
            out,
            [
                0.0, 0.0, 0.0, // pad 0
                0.0, 0.0, 0.0, // pad 1
                1.0, 2.0, 3.0, // frame 0
                4.0, 5.0, 0.0, // frame 1
            ]
        );
    }

    #[test]
    fn push_wrap_and_reset() {
        let mut hist: ObsHistory<2, 3> = ObsHistory::new();
        hist.push(&[1.0, 1.5]);
        hist.push(&[2.0, 2.5]);
        hist.push(&[3.0, 3.5]);
        assert!(hist.is_full());
        assert_eq!(hist.len(), 3);

        let mut out = [0.0_f32; 6];
        hist.flatten_oldest_first(&mut out);
        assert_eq!(out, [1.0, 1.5, 2.0, 2.5, 3.0, 3.5]);

        // Overwrite oldest two frames
        hist.push(&[4.0, 4.5]);
        hist.push(&[5.0, 5.5]);
        assert_eq!(hist.len(), 3);
        hist.flatten_oldest_first(&mut out);
        assert_eq!(out, [3.0, 3.5, 4.0, 4.5, 5.0, 5.5]);

        // Truncated output slice never panics
        let mut short = [0.0_f32; 3];
        hist.flatten_oldest_first(&mut short);
        assert_eq!(short, [3.0, 3.5, 4.0]);

        hist.reset();
        assert_eq!(hist.len(), 0);
        assert!(hist.is_empty());
        hist.flatten_oldest_first(&mut out);
        assert_eq!(out, [0.0_f32; 6]);
    }
}
