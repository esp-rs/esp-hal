use super::{AC_TABLE_CAPACITY, DC_TABLE_CAPACITY, DecodeInfo, format::Conversion, parser::Header};
use crate::{
    jpeg::{
        hardware::{Codec, QuantizationSlot, set_picture_size, write_quantization_table},
        tables::{HuffmanTable, ZIGZAG},
    },
    pac::jpeg::int_raw::R as InterruptStatus,
    peripherals::{DMA2D, JPEG},
};

pub(super) fn configure_jpeg(codec: &mut Codec<'_>, header: &Header<'_>, info: &DecodeInfo) {
    codec.prepare_frame(|w| {
        w.mode().set_bit();
        w.dht_fifo_en().set_bit();
    });
    // The decoder must see zero dimensions before a new image is configured.
    // See <https://github.com/espressif/esp-idf/blob/0e6b480f858c69862ffb6001d96e9eef74599a6e/components/esp_driver_jpeg/jpeg_decode.c#L822-L824>.
    set_picture_size(0, 0);
    set_picture_size(info.output_width, info.output_height);

    let jpeg = JPEG::regs();
    jpeg.decode_conf().write(|w| unsafe {
        w.component_num().bits(header.frame.components.len() as u8);
        w.restart_interval().bits(header.restart_interval)
    });
    for (slot, &[id, factors, quantization]) in header.frame.components.iter().enumerate() {
        jpeg.c(slot).write(|w| unsafe {
            w.id().bits(id);
            w.x_factor().bits(factors >> 4);
            w.y_factor().bits(factors & 0x0f);
            w.dqt_tbl_sel().bits(quantization)
        });
    }
    jpeg.dqt_info().reset();
    jpeg.dht_info().reset();
    let slots = [
        QuantizationSlot::T0,
        QuantizationSlot::T1,
        QuantizationSlot::T2,
        QuantizationSlot::T3,
    ];
    for (slot, table) in slots.into_iter().zip(header.quantization) {
        if let Some(table) = table {
            let mut ordered = [0; 64];
            for (index, value) in ZIGZAG.into_iter().zip(table) {
                ordered[usize::from(index)] = *value;
            }
            write_quantization_table(slot, &ordered);
        }
    }
    write_huffman_tables(header);
}

fn write_huffman_tables(header: &Header<'_>) {
    let jpeg = JPEG::regs();
    macro_rules! write_table {
        ($table:expr, $capacity:expr, $length:ident, $minimum:ident, $symbol:ident) => {
            if let Some(HuffmanTable { counts, symbols }) = $table {
                let mut total = 0;
                let mut code = 0;
                for (index, &count) in counts.iter().enumerate() {
                    total += u32::from(count);
                    // Hardware expects left-aligned 16-bit minimum codes, with 0xffff for empty
                    // lengths.
                    // See <https://github.com/espressif/esp-idf/blob/0e6b480f858c69862ffb6001d96e9eef74599a6e/components/esp_hal_jpeg/jpeg_hal.c#L35-L48>.
                    let min = if count == 0 {
                        0xffff
                    } else {
                        code << (15 - index)
                    };
                    jpeg.$length().write(|w| unsafe { w.$length().bits(total) });
                    jpeg.$minimum().write(|w| unsafe { w.$minimum().bits(min) });
                    code = (code + u32::from(count)) << 1;
                }
                for value in symbols
                    .iter()
                    .copied()
                    .chain(core::iter::repeat(0))
                    .take($capacity)
                {
                    jpeg.$symbol()
                        .write(|w| unsafe { w.$symbol().bits(u32::from(value)) });
                }
            }
        };
    }

    write_table!(
        header.dc[0],
        DC_TABLE_CAPACITY,
        dht_totlen_dc0,
        dht_codemin_dc0,
        dht_val_dc0
    );
    write_table!(
        header.dc[1],
        DC_TABLE_CAPACITY,
        dht_totlen_dc1,
        dht_codemin_dc1,
        dht_val_dc1
    );
    write_table!(
        header.ac[0],
        AC_TABLE_CAPACITY,
        dht_totlen_ac0,
        dht_codemin_ac0,
        dht_val_ac0
    );
    write_table!(
        header.ac[1],
        AC_TABLE_CAPACITY,
        dht_totlen_ac1,
        dht_codemin_ac1,
        dht_val_ac1
    );
}

pub(super) fn decode_error(status: &InterruptStatus) -> bool {
    status.rle_parallel_err().bit()
        || status.cid_err().bit()
        || status.c_dht_dc_id_err().bit()
        || status.c_dht_ac_id_err().bit()
        || status.c_dqt_id_err().bit()
        || status.rst_uxp_err().bit()
        || status.rst_check_none_err().bit()
        || status.rst_check_pos_err().bit()
        || status.scan_check_none_err().bit()
        || status.scan_check_pos_err().bit()
        || status.uxp_det().bit()
        || status.de_frame_eof_err().bit()
        || status.de_frame_eof_lack().bit()
        || status.sos_unmatch_err().bit()
        || status.marker_err_fst_scan().bit()
        || status.marker_err_other_scan().bit()
        || status.undet().bit()
        || status.decode_timeout().bit()
}

pub(super) fn configure_output(conversion: Conversion) {
    // DMA2D RX0 color-convert and post-scramble encodings:
    // input: 0 = YCbCr, 7 = bypass; output: 0 = RGB565, 1 = 24-bit (RGB888/VUY444), 3 = YUV420;
    // order: 0 = unchanged, 1 = swap 16-bit bytes, 5 = reverse 3-byte RGB order.
    let (input, process, output, order) = match conversion {
        Conversion::Direct => (7, false, 1, 0),
        Conversion::ToVuy444 => (0, false, 1, 0),
        Conversion::ToYuv420 => (0, false, 3, 0),
        Conversion::Rgb565 { big_endian } => (0, true, 0, u8::from(big_endian)),
        Conversion::Rgb888 { rgb_order } => (0, true, 1, if rgb_order { 5 } else { 0 }),
    };
    if process {
        write_rgb_coefficients();
    }
    let dma = DMA2D::regs();
    dma.in_color_convert_ch0().write(|w| unsafe {
        w.in_color_input_sel_ch().bits(input);
        w.in_color_3b_proc_en_ch().bit(process);
        w.in_color_output_sel_ch().bits(output)
    });
    dma.in_scramble_ch0()
        .write(|w| unsafe { w.in_scramble_sel_post_ch().bits(order) });
}

pub(super) fn reset_output() {
    let dma = DMA2D::regs();
    dma.in_color_convert_ch0().reset();
    dma.in_scramble_ch0().reset();
}

fn write_rgb_coefficients() {
    // Full-range JPEG YCbCr to RGB coefficients. The DMA2D scale factor is 256.
    const fn pack(a: i32, b: i32, c: i32, d: i32) -> (u32, u32) {
        (
            ((a & 0x3ff) | ((b & 0x7ff) << 10)) as u32,
            ((c & 0x3ff) | ((d & 0x3ffff) << 10)) as u32,
        )
    }
    let (r0, r1) = pack(256, 0, 359, -359 * 128);
    let (g0, g1) = pack(256, -88, -183, (88 + 183) * 128);
    let (b0, b1) = pack(256, 454, 0, -454 * 128);
    let dma = DMA2D::regs();
    dma.in_color_param0_ch0()
        .write(|w| unsafe { w.in_color_param_h0_ch().bits(r0) });
    dma.in_color_param1_ch0()
        .write(|w| unsafe { w.in_color_param_h1_ch().bits(r1) });
    dma.in_color_param2_ch0()
        .write(|w| unsafe { w.in_color_param_m0_ch().bits(g0) });
    dma.in_color_param3_ch0()
        .write(|w| unsafe { w.in_color_param_m1_ch().bits(g1) });
    dma.in_color_param4_ch0()
        .write(|w| unsafe { w.in_color_param_l0_ch().bits(b0) });
    dma.in_color_param5_ch0()
        .write(|w| unsafe { w.in_color_param_l1_ch().bits(b1) });
}
