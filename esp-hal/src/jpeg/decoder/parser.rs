use super::{
    AC_TABLE_CAPACITY,
    DC_TABLE_CAPACITY,
    DecodeError::{self, InvalidJpeg, UnsupportedJpeg},
};
use crate::jpeg::{
    Subsampling,
    tables::{HuffmanTable, STANDARD_AC, STANDARD_DC},
};

fn parse_huffman_table(data: &[u8], ac: bool) -> Result<(HuffmanTable<'_>, &[u8]), DecodeError> {
    let (counts, data) = data.split_first_chunk::<16>().ok_or(InvalidJpeg)?;
    let mut code = 0;
    let mut count = 0;
    for (index, &codes) in counts.iter().enumerate() {
        code += u32::from(codes);
        // JPEG reserves the all-ones code at every length.
        if code >= 1 << (index + 1) {
            return Err(InvalidJpeg);
        }
        code <<= 1;
        count += usize::from(codes);
    }
    let capacity = if ac {
        AC_TABLE_CAPACITY
    } else {
        DC_TABLE_CAPACITY
    };
    if count == 0 || count > capacity {
        return Err(InvalidJpeg);
    }
    let (symbols, remaining) = data.split_at_checked(count).ok_or(InvalidJpeg)?;
    let valid = |&symbol: &u8| {
        if ac {
            matches!(symbol, 0 | 0xf0) || matches!(symbol & 0x0f, 1..=10)
        } else {
            symbol <= 11
        }
    };
    if !symbols.iter().all(valid) {
        return Err(InvalidJpeg);
    }
    Ok((HuffmanTable { counts, symbols }, remaining))
}

pub(super) struct Frame<'a> {
    pub(super) width: u16,
    pub(super) height: u16,
    pub(super) subsampling: Subsampling,
    pub(super) components: &'a [[u8; 3]],
}

impl<'a> Frame<'a> {
    fn parse(data: &'a [u8]) -> Result<Self, DecodeError> {
        let (&[precision, yh, yl, xh, xl, count], data) =
            data.split_first_chunk().ok_or(InvalidJpeg)?;
        if precision != 8 || !matches!(count, 1 | 3) {
            return Err(UnsupportedJpeg);
        }
        let width = u16::from_be_bytes([xh, xl]);
        let height = u16::from_be_bytes([yh, yl]);
        if width == 0 || height == 0 {
            return Err(InvalidJpeg);
        }
        let (components, trailing) = data.as_chunks::<3>();
        if !trailing.is_empty() || components.len() != usize::from(count) {
            return Err(InvalidJpeg);
        }
        if components
            .iter()
            .enumerate()
            .any(|(index, &[id, _, table])| {
                table >= 4 || components[..index].iter().any(|item| item[0] == id)
            })
        {
            return Err(InvalidJpeg);
        }
        let subsampling = match components {
            [[_, 0x11, _]] => Subsampling::Grayscale,
            [[b'R', _, _], [b'G', _, _], [b'B', _, _]] => return Err(UnsupportedJpeg),
            [[_, y, _], [_, 0x11, _], [_, 0x11, _]] => [
                Subsampling::Yuv444,
                Subsampling::Yuv422,
                Subsampling::Yuv420,
            ]
            .into_iter()
            .find(|sampling| sampling.luma_sampling_factor() == *y)
            .ok_or(UnsupportedJpeg)?,
            _ => return Err(UnsupportedJpeg),
        };
        Ok(Self {
            width,
            height,
            subsampling,
            components,
        })
    }
}

pub(super) struct Header<'a> {
    pub(super) frame: Frame<'a>,
    pub(super) quantization: [Option<&'a [u8; 64]>; 4],
    pub(super) dc: [Option<HuffmanTable<'a>>; 2],
    pub(super) ac: [Option<HuffmanTable<'a>>; 2],
    pub(super) restart_interval: u16,
    scan: &'a [u8],
    entropy_offset: usize,
}

impl<'a> Header<'a> {
    pub(super) fn scan(&self) -> Result<&'a [u8], DecodeError> {
        let end = self.scan[self.entropy_offset..]
            .windows(2)
            .rposition(|marker| marker == [0xff, 0xd9])
            .filter(|&offset| offset != 0)
            .ok_or(InvalidJpeg)?;
        Ok(&self.scan[..self.entropy_offset + end + 2])
    }

    pub(super) fn parse(mut input: &'a [u8]) -> Result<Self, DecodeError> {
        input = input.strip_prefix(&[0xff, 0xd8]).ok_or(InvalidJpeg)?;
        let mut frame = None;
        let mut quantization = [None; 4];
        let mut dc = [None; 2];
        let mut ac = [None; 2];
        let mut restart_interval = 0;
        let mut has_huffman = false;
        let mut adobe_transform = None;
        loop {
            while input.starts_with(&[0xff, 0xff]) {
                input = &input[1..];
            }
            let scan = input;
            let (&[0xff, marker], remaining) = input.split_first_chunk().ok_or(InvalidJpeg)? else {
                return Err(InvalidJpeg);
            };
            let (length, remaining) = remaining.split_first_chunk().ok_or(InvalidJpeg)?;
            let length = usize::from(u16::from_be_bytes(*length))
                .checked_sub(2)
                .ok_or(InvalidJpeg)?;
            let (mut segment, remaining) = remaining.split_at_checked(length).ok_or(InvalidJpeg)?;
            input = remaining;
            match marker {
                0xc0 if frame.is_none() => frame = Some(Frame::parse(segment)?),
                0xc0 => return Err(InvalidJpeg),
                0xc1..=0xcf if marker != 0xc4 => return Err(UnsupportedJpeg),
                0xc4 => {
                    if segment.is_empty() {
                        return Err(InvalidJpeg);
                    }
                    has_huffman = true;
                    while let Some((&tag, data)) = segment.split_first() {
                        let (class, index) = (tag >> 4, usize::from(tag & 0x0f));
                        let tables = match class {
                            0 => &mut dc,
                            1 => &mut ac,
                            _ => return Err(InvalidJpeg),
                        };
                        let slot = tables.get_mut(index).ok_or(UnsupportedJpeg)?;
                        let (table, remaining) = parse_huffman_table(data, class == 1)?;
                        *slot = Some(table);
                        segment = remaining;
                    }
                }
                0xdb => {
                    if segment.is_empty() {
                        return Err(InvalidJpeg);
                    }
                    while let Some((&tag, data)) = segment.split_first() {
                        if tag >> 4 != 0 {
                            return Err(UnsupportedJpeg);
                        }
                        let slot = quantization.get_mut(usize::from(tag)).ok_or(InvalidJpeg)?;
                        let (table, remaining) = data.split_first_chunk().ok_or(InvalidJpeg)?;
                        if table.contains(&0) {
                            return Err(InvalidJpeg);
                        }
                        *slot = Some(table);
                        segment = remaining;
                    }
                }
                0xdd => {
                    restart_interval =
                        u16::from_be_bytes(segment.try_into().map_err(|_| InvalidJpeg)?)
                }
                0xee if segment.starts_with(b"Adobe") => {
                    adobe_transform = Some(*segment.get(11).ok_or(InvalidJpeg)?);
                }
                0xe0..=0xef | 0xfe => {}
                0xda => {
                    let frame = frame.ok_or(InvalidJpeg)?;
                    if frame.subsampling.has_chroma()
                        && adobe_transform.is_some_and(|value| value != 1)
                    {
                        return Err(UnsupportedJpeg);
                    }
                    if !has_huffman {
                        dc = STANDARD_DC.map(Some);
                        ac = STANDARD_AC.map(Some);
                    }
                    let (&count, data) = segment.split_first().ok_or(InvalidJpeg)?;
                    if usize::from(count) != frame.components.len() {
                        return Err(UnsupportedJpeg);
                    }
                    let (components, parameters) = data
                        .split_at_checked(2 * usize::from(count))
                        .ok_or(InvalidJpeg)?;
                    if parameters != [0, 63, 0] {
                        return Err(UnsupportedJpeg);
                    }
                    for (&[id, selectors], &[frame_id, _, quant]) in
                        components.as_chunks::<2>().0.iter().zip(frame.components)
                    {
                        if id != frame_id
                            || quantization[usize::from(quant)].is_none()
                            || dc
                                .get(usize::from(selectors >> 4))
                                .is_none_or(Option::is_none)
                            || ac
                                .get(usize::from(selectors & 0x0f))
                                .is_none_or(Option::is_none)
                        {
                            return Err(InvalidJpeg);
                        }
                    }
                    return Ok(Self {
                        frame,
                        quantization,
                        dc,
                        ac,
                        restart_interval,
                        scan,
                        entropy_offset: 4 + length,
                    });
                }
                _ => return Err(InvalidJpeg),
            }
        }
    }
}
