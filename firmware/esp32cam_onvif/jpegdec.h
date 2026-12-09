#pragma once

// A fast baseline JPEG decoder for the OV2640's own JPEG output, made for feeding the H.264
// encoder: it gives planar Y plus 4:2:0 Cb and Cr (no colour conversion), which is the layout H.264
// wants. Supports 8-bit baseline Huffman JPEGs with 4:2:2 or 4:2:0 chroma, with or without restart
// markers.
//
// It decodes 16 rows at a time, so the picture never has to be held whole, and only as far as the
// encoder needs: the encoder codes just the macroblocks that changed, and decides which those are
// from the luma's 2x2 means. So jpegStrip keeps each block as its coefficients (or as its pixels,
// where those take less room), plus those means, and jpegRenderMb makes the pixels of a macroblock
// when it's coded.

#include <stddef.h>
#include <stdint.h>

// Reads the headers. Returns false and sets *err if the JPEG can't be decoded or isn't
// width x height (a multiple of 16 both ways).
bool jpegStart(const uint8_t *jpg, size_t len, int width, int height, const char **err);

// Decodes the next 16 rows into store (jpegStripWords(width) 32-bit words, only accessed 32 bits at
// a time, so it may be in IRAM) and map: the luma's 2x2 means, 8 rows with a stride of width / 2,
// each (sum + 2) / 4 of the decoded pixels, or within 1 of that where it's computed from a block's
// coefficients. With pixels true, every block is kept as pixels (more work here, less in
// jpegRenderMb, and the means are exact). Returns false and sets *err on corrupt data.
size_t jpegStripWords(int width);
bool jpegStrip(uint32_t *store, uint8_t *map, bool pixels, const char **err);

// Writes the pixels of macroblock column mbx of a decoded strip: y 16x16 (stride 16), u and v 8x8
// (stride 8), all 4-byte aligned. Any thread may call it once it has the strip.
void jpegRenderMb(const uint32_t *store, int mbx, uint8_t *y, uint8_t *u, uint8_t *v);
