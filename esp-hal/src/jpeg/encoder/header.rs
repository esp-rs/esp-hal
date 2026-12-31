use crate::jpeg::{
    Subsampling,
    tables::{STANDARD_AC, STANDARD_DC, ZIGZAG},
};

// A COM segment pads the header so the DMA payload starts on a separate cache line.
pub(super) const LEN: usize = 640;
const SEGMENT_OVERHEAD: usize = 4;

pub(super) fn quantization_tables(
    quality: u8,
    subsampling: Subsampling,
) -> ([u8; 64], Option<[u8; 64]>) {
    let quality = u32::from(quality);
    let scale = if quality < 50 {
        5000 / quality
    } else {
        200 - 2 * quality
    };
    let scale_table = |base: [u8; 64]| {
        base.map(|value| ((u32::from(value) * scale + 50) / 100).clamp(1, 255) as u8)
    };
    (
        scale_table(LUMINANCE_QUANTIZATION_TABLE),
        subsampling
            .has_chroma()
            .then(|| scale_table(CHROMINANCE_QUANTIZATION_TABLE)),
    )
}

pub(super) fn write(
    output: &mut [u8; LEN],
    width: u16,
    height: u16,
    subsampling: Subsampling,
    luminance: &[u8; 64],
    chrominance: Option<&[u8; 64]>,
) {
    let has_chroma = chrominance.is_some();
    let mut header = Header { output, len: 0 };
    header.bytes(&[0xff, 0xd8]);
    header.segment(0xe0, &[b"JFIF\0\x01\x01\0\0\x01\0\x01\0\0"]);
    let mut quantization_table = |id, table: &[u8; 64]| {
        let zigzag = ZIGZAG.map(|index| table[usize::from(index)]);
        header.segment(0xdb, &[&[id], &zigzag]);
    };
    quantization_table(0, luminance);
    if let Some(chrominance) = chrominance {
        quantization_table(1, chrominance);
    }
    let component_count = if has_chroma { 3 } else { 1 };
    let components = [
        [1, subsampling.luma_sampling_factor(), 0],
        [2, 0x11, 1],
        [3, 0x11, 1],
    ];
    header.segment(
        0xc0,
        &[
            &[8],
            &height.to_be_bytes(),
            &width.to_be_bytes(),
            &[component_count],
            components[..usize::from(component_count)].as_flattened(),
        ],
    );
    let huffman_table_count = if has_chroma { 4 } else { 2 };
    for (id, table) in [
        (0x00, STANDARD_DC[0]),
        (0x10, STANDARD_AC[0]),
        (0x01, STANDARD_DC[1]),
        (0x11, STANDARD_AC[1]),
    ]
    .into_iter()
    .take(huffman_table_count)
    {
        header.segment(0xc4, &[&[id], table.counts, table.symbols]);
    }
    let scan: &[u8] = if has_chroma {
        &[3, 1, 0, 2, 0x11, 3, 0x11, 0, 63, 0]
    } else {
        &[1, 1, 0, 0, 63, 0]
    };
    let padding = LEN - header.len - scan.len() - 2 * SEGMENT_OVERHEAD;
    header.bytes(&[0xff, 0xfe]);
    header.bytes(&((padding + 2) as u16).to_be_bytes());
    header.output[header.len..][..padding].fill(0);
    header.len += padding;
    header.segment(0xda, &[scan]);
}

struct Header<'a> {
    output: &'a mut [u8; LEN],
    len: usize,
}

impl Header<'_> {
    fn bytes(&mut self, bytes: &[u8]) {
        let end = self.len + bytes.len();
        self.output[self.len..end].copy_from_slice(bytes);
        self.len = end;
    }

    fn segment(&mut self, marker: u8, parts: &[&[u8]]) {
        let length = 2 + parts.iter().map(|part| part.len() as u16).sum::<u16>();
        self.bytes(&[0xff, marker]);
        self.bytes(&length.to_be_bytes());
        for part in parts {
            self.bytes(part);
        }
    }
}

const LUMINANCE_QUANTIZATION_TABLE: [u8; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56,
    14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113,
    92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
];

const CHROMINANCE_QUANTIZATION_TABLE: [u8; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
];
