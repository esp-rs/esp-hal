use core::{
    iter::{FusedIterator, Peekable},
    ops::ControlFlow,
};

#[cfg(place_rmt_driver_in_ram)]
use procmacros::ram;

use super::{DynChannelAccess, PulseCode, Tx, TxError};

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(super) enum WriterState {
    // There's still data left to write
    Active,
    // All data and the final end marker are in channel RAM
    Done,
}

#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(super) struct RmtWriter {
    // Position of the driver's end marker in channel RAM. The next code goes here.
    offset: u16,

    // Once `Done`: the hardware read position after a stop at the code that ends the data.
    stop_offset: u16,

    state: WriterState,
}

// The data of a transmission: a slice, or the codes of an iterator.
pub(super) trait CodeSource {
    // Removes the next code.
    fn pop(&mut self) -> Option<PulseCode>;

    // Removes up to `max_count` codes and writes them to the channel RAM ring, starting at
    // `start` and wrapping at `memsize`. Stops after a code with a zero length. Returns the number
    // of codes and whether the last one has a zero length.
    //
    // Safety: `ram` is the start of `memsize` codes of channel RAM, `start < memsize` and
    // `max_count <= memsize`.
    unsafe fn pop_to_ring(
        &mut self,
        ram: *mut PulseCode,
        memsize: usize,
        start: usize,
        max_count: usize,
    ) -> (usize, bool);

    // Returns whether no code is left.
    fn is_exhausted(&mut self) -> bool;
}

impl CodeSource for &[PulseCode] {
    #[inline(always)]
    fn pop(&mut self) -> Option<PulseCode> {
        self.split_off_first().copied()
    }

    #[inline(always)]
    unsafe fn pop_to_ring(
        &mut self,
        ram: *mut PulseCode,
        memsize: usize,
        start: usize,
        max_count: usize,
    ) -> (usize, bool) {
        let mut count = self.len().min(max_count);
        let end = self[..count].iter().position(|code| code.is_end_marker());
        if let Some(index) = end {
            count = index + 1;
        }

        // The panic can never trigger since count <= self.len()!
        let src = self.split_off(..count).unwrap();
        let first = (memsize - start).min(count);
        for (i, code) in src[..first].iter().enumerate() {
            unsafe { ram.add(start + i).write_volatile(*code) };
        }
        for (i, code) in src[first..].iter().enumerate() {
            unsafe { ram.add(i).write_volatile(*code) };
        }

        (count, end.is_some())
    }

    #[inline(always)]
    fn is_exhausted(&mut self) -> bool {
        self.is_empty()
    }
}

// `Peekable` tells whether the iterator has ended before the hardware reaches the end marker. A
// fused iterator does not resume after its end.
impl<I: FusedIterator<Item = PulseCode>> CodeSource for Peekable<I> {
    #[inline(always)]
    fn pop(&mut self) -> Option<PulseCode> {
        self.next()
    }

    #[inline(always)]
    unsafe fn pop_to_ring(
        &mut self,
        ram: *mut PulseCode,
        memsize: usize,
        start: usize,
        max_count: usize,
    ) -> (usize, bool) {
        if max_count == 0 {
            return (0, false);
        }

        // `try_fold` instead of `next`: nested iterators such as `flat_map` then run as nested
        // loops, which is much faster than resuming them for each code.
        let flow = self.try_fold((0, start), |(count, position), code| {
            unsafe { ram.add(position).write_volatile(code) };
            let count = count + 1;
            let position = if position + 1 == memsize {
                0
            } else {
                position + 1
            };
            if code.is_end_marker() {
                ControlFlow::Break((count, true))
            } else if count == max_count {
                ControlFlow::Break((count, false))
            } else {
                ControlFlow::Continue((count, position))
            }
        });
        match flow {
            ControlFlow::Break(result) => result,
            ControlFlow::Continue((count, _)) => (count, false),
        }
    }

    #[inline(always)]
    fn is_exhausted(&mut self) -> bool {
        self.peek().is_none()
    }
}

impl RmtWriter {
    pub(super) fn new() -> Self {
        Self {
            offset: 0,
            stop_offset: 0,
            state: WriterState::Active,
        }
    }

    #[inline]
    pub(super) fn state(&self) -> WriterState {
        self.state
    }

    // Copies codes from `data` to the channel RAM and removes them from `data`.
    //
    // An end marker always follows the last written code. If `initial` is set, this fills the
    // RAM except for that end marker. Otherwise, it appends half the RAM. The first new code
    // replaces the old end marker, and it is written last: the hardware reads either the old end
    // marker and stops, or the new code and continues. So a late call ends the transmission
    // cleanly instead of sending old RAM contents.
    //
    // The transmission ends at the first code with a zero length, so nothing after it is copied.
    #[cfg_attr(place_rmt_driver_in_ram, ram)]
    pub(super) fn write(
        &mut self,
        data: &mut impl CodeSource,
        raw: DynChannelAccess<Tx>,
        initial: bool,
    ) {
        if self.state != WriterState::Active {
            return;
        }

        debug_assert!(!initial || self.offset == 0);

        let ram = raw.channel_ram_start();
        let memsize = raw.memsize().codes();

        let max_count = if initial { memsize - 1 } else { memsize / 2 };
        let offset = self.offset as usize;

        let (count, ended) = match data.pop() {
            None => (0, false),
            Some(first) => unsafe {
                let (rest, ended) = if first.is_end_marker() {
                    (0, true)
                } else {
                    data.pop_to_ring(ram, memsize, (offset + 1) % memsize, max_count - 1)
                };
                ram.add((offset + 1 + rest) % memsize)
                    .write_volatile(PulseCode::end_marker());
                ram.add(offset).write_volatile(first);
                (1 + rest, ended)
            },
        };

        let new_offset = (offset + count) % memsize;
        self.offset = new_offset as u16;

        if ended || data.is_exhausted() {
            self.state = WriterState::Done;

            // The hardware stops at the last copied code if it ends the data, otherwise at the
            // driver's end marker. After the stop, its read position is one code further.
            let stop = if ended {
                (new_offset + memsize - 1) % memsize
            } else {
                new_offset
            };
            self.stop_offset = ((stop + 1) % memsize) as u16;
        }
    }

    // Checks, after the end of the transmission, that the hardware stopped at the end of the
    // data and not at an earlier end marker because a refill came too late.
    pub(super) fn finish(&self, raw: DynChannelAccess<Tx>) -> Result<(), TxError> {
        if self.state == WriterState::Done && raw.hw_offset() == self.stop_offset as usize {
            Ok(())
        } else {
            Err(TxError::Underrun)
        }
    }
}
