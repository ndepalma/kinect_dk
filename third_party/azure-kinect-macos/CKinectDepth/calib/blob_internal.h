/* Private to Sources/CKinectDepth/calib/. Not installed.
 *
 * Every BLOCK_* offset below is relative to the block start and therefore
 * includes the 24-byte block info record. Mixing this convention with
 * payload-relative offsets is the easiest way to misparse the blob. */
#ifndef KINECT_CALIB_BLOB_INTERNAL_H
#define KINECT_CALIB_BLOB_INTERNAL_H

#include "kinect_calibration.h"

/* CAL_FILE_HEADER_V1, 16 bytes. Byte 7 holds the offset at which the block
   chain starts. */
#define CALIB_FILE_HEADER_BYTES 16
#define CALIB_CHAIN_START_OFF 7

/* BLOCK_INFO_V1, 24 bytes: BlockID:u8 BlockVersion:u8 BlockCalibVer:u16
   BlockSize:u32 CheckSum:u64 CalYear:u16 Month/Day/Hour/Min/Sec/Pass:u8.
   BlockSize counts this record, so the walk is off += BlockSize. */
#define CALIB_BLOCK_INFO_BYTES 24
#define CALIB_BLOCK_ID_OFF 0
#define CALIB_BLOCK_VERSION_OFF 1
#define CALIB_BLOCK_SIZE_OFF 4

/* GEOMETRIC (71): version 3, 96 bytes, no Mode/FreqIndex -- one block covers
   all modes. Fourteen floats at +0x28: Fc1 Fc2 cc1 cc2 Cx Cy Kc1..Kc6 Tx Ty. */
#define GEOM_BLOCK_VERSION 3
#define GEOM_BLOCK_BYTES 96
#define GEOM_CALIB_WIDTH_OFF 0x18
#define GEOM_CALIB_HEIGHT_OFF 0x1a
#define GEOM_PARAMS_OFF 0x28

/* GLOBAL_TEMP_CORRECTION (84): 96 bytes. */
#define GLOBAL_BLOCK_BYTES 96
#define GLOBAL_MODE_OFF 0x18
#define GLOBAL_FREQ_INDEX_OFF 0x19
#define GLOBAL_CAPTURE_NUM_OFF 0x1a
#define GLOBAL_AMPLITUDE_COEFF_OFF 0x20
#define GLOBAL_PHASE_COEFF_OFF 0x40

/* SPATIAL_TEMP_CORRECTION (83): 0x90 header, then int16 PerColumnOffsets. */
#define SPATIAL_MODE_OFF 0x18
#define SPATIAL_FREQ_INDEX_OFF 0x19
#define SPATIAL_FREQ_OFF 0x1a
#define SPATIAL_N_ROWS_OFF 0x20
#define SPATIAL_N_COLS_OFF 0x22
#define SPATIAL_OFFSET_ROWS_OFF 0x24
#define SPATIAL_OFFSET_COLS_OFF 0x26
#define SPATIAL_ROW_TEMP_COEFF_OFF 0x48
#define SPATIAL_COLUMN_TEMP_COEFF_OFF 0x58
#define SPATIAL_BASE_CAL_TEMPERATURE_OFF 0x80
#define SPATIAL_TABLE_OFF 0x90

/* P0_TABLE (80): 0x30 header, then float coefficients. The FreqIndex byte here
   is 1-based, unlike every other block; kinect_calib_p0_table normalises it. */
#define P0_MODE_OFF 0x18
#define P0_FREQ_INDEX_OFF 0x19
#define P0_FREQ_OFF 0x1a
#define P0_N_ROWS_COEFFS_OFF 0x1e
#define P0_N_COLS_COEFFS_OFF 0x1f
#define P0_N_ROWS_OFF 0x28
#define P0_N_COLS_OFF 0x2a
#define P0_COEFFS_OFF 0x30

uint8_t kinect_calib_rd_u8(const uint8_t *p);
uint16_t kinect_calib_rd_u16(const uint8_t *p);
uint32_t kinect_calib_rd_u32(const uint8_t *p);
int16_t kinect_calib_rd_i16(const uint8_t *p);
float kinect_calib_rd_f32(const uint8_t *p);

/* Offset of the first block whose id is `want_id` and whose bytes at mode_off
 * and freq_off match. Pass mode_off < 0 to match on id alone.
 *
 * Starts at `from_off`, or at the chain start when from_off is 0. Returns
 * SIZE_MAX when no block matches or the chain is malformed.
 *
 * The bounds check before reading the two key bytes covers whichever of
 * mode_off and freq_off is larger, so callers are free to pass them in either
 * order -- there is no assumption here about which one sits closer to the
 * block start. */
size_t kinect_calib_find_block(const uint8_t *blob, size_t blob_len, size_t from_off,
                               uint8_t want_id, int mode, int freq_index,
                               int mode_off, int freq_off);

/* Offset of the chain start, or SIZE_MAX if the blob is too short. */
size_t kinect_calib_chain_start(const uint8_t *blob, size_t blob_len);

#endif /* KINECT_CALIB_BLOB_INTERNAL_H */
