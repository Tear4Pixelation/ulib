#pragma once

#include "geom.h"
#include <vector>

// The "make it look scanned rather than photographed" half of document scanning.  What actually separates
//  the two is not resolution, it is even lighting: a photo of a page carries the shadow of the phone and
//  whatever lamp is in the room, and that is what makes it read as a snapshot.  Dividing the image by the
//  paper's own brightness at every point removes exactly that.
// The paper brightness is estimated with the ink taken out (a morphological closing on a coarse grid),
//  not by blurring the photo: a blur averages the ink into the background, so dense text and highlighter
//  came out grey, and a radius wide enough to ignore text cannot follow the hard edge of a hand's shadow.
// As with imagewarp, these take raw RGBA buffers rather than Image so that this translation unit stays
//  free of the Painter/nanovg dependency and can be unit tested on its own.  Buffers are 4 bytes per
//  pixel with alpha at byte offset 3; alpha is passed through untouched.
// All of these run once, when the user picks a filter in the scan dialog, not per frame.

enum ScanFilter {
  SCAN_ORIGINAL = 0,  // leave the warped photo alone
  SCAN_COLOR,         // flatten illumination per channel (also neutralizes color casts), whiten the paper
  SCAN_GREYSCALE,     // as above but on luma only
  SCAN_MONO           // black ink on white - tiny as PNG, which keeps .svgz small
};

// The paper's color as the user picked it on the photo (the scan dialog's pipette), or none for automatic.
//  Only its tint is used, never its brightness: the lighting changes across the page, the tint does not.
//  With it, the paper's tint is known rather than taken as the most common bright color (which is the
//  content's on a page mostly covered by a picture or colored paper), and any large area of another tint
//  is content, kept in its own color, rather than paper to be bleached white.
struct PaperColor {
  bool picked = false;
  float rgb[3] = {255, 255, 255};
};

// everything below works in place

void enhanceDocument(unsigned int* pixels, int width, int height, ScanFilter filter,
    const PaperColor& paperColor = PaperColor());

// building blocks, exposed separately so they can be tested and retuned independently

// The paper's color at every point, on a coarse grid (about 512 cells along the long side) that is
//  bilinearly interpolated back to full size.
struct PaperBackground {
  int gridWidth = 0, gridHeight = 0;
  int cellSize = 1;             // pixels per grid cell
  std::vector<float> rgb;       // 3 floats per cell, 0-255
};
void estimatePaperBackground(const unsigned int* pixels, int width, int height, PaperBackground& background,
    const PaperColor& paperColor = PaperColor());

// divide by the paper background: lumaOnly gives greyscale (and so needs no white balance); otherwise each
//  channel is divided by its own paper level, which also white balances a warm lamp or blue window light
void flattenIllumination(unsigned int* pixels, int width, int height, bool lumaOnly,
    const PaperColor& paperColor = PaperColor());

// the paper color around (x, y) in a photo: each channel's median over a small square, so a stroke of ink
//  under the finger does not decide it.  Returns picked = false off the photo.
PaperColor samplePaperColor(const unsigned int* pixels, int width, int height, int x, int y, int radius);
// unsharp mask on luma only (no color fringes); amount 0.6 is a mild text sharpen
void sharpenLuma(unsigned int* pixels, int width, int height, float amount);
// for a flattened page: paper noise and texture go to pure white through a soft knee, and faint ink is
//  darkened by a bounded gain.  Works on each pixel's darkness, so ink and highlighter keep their hue.
void whitenPaper(unsigned int* pixels, int width, int height);
void toGreyscale(unsigned int* pixels, int width, int height);
// black and white for a flattened page: a pixel is ink where it is darker than half the darkest ink near
//  it (and never on noise-level darkness).  Highlighter does not count as ink, pencil does.
void binarizeDocument(unsigned int* pixels, int width, int height);

// dstPix must have room for the rotated result: quarterTurns odd swaps width and height
void rotateQuarterTurns(const unsigned int* srcPix, int srcw, int srch, unsigned int* dstPix, int quarterTurns);
