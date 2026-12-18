#pragma once

#include <vector>
#include "homography.h"

class ThreadPool;

// Perspective ("keystone") correction for document scanning: given the four corners of a page in a photo,
//  produce a head-on view of it.  Painter/nanovg can't do this - its paint matrices are affine - and a GL
//  path would need a custom shader plus an FBO readback, so this is a plain CPU implementation.  It runs
//  once per scan, not per frame, so that is the right tradeoff.
// These take raw RGBA buffers rather than Image deliberately: it keeps this translation unit free of the
//  Painter/nanovg dependency that image.cpp pulls in, so it can be unit tested on its own.  Buffers are
//  the usual Image layout - 4 bytes per pixel with alpha at byte offset 3 (accessed as bytes, so this does
//  not depend on endianness).  RGB order is irrelevant, since channels 0-2 are only ever averaged.

// quad corners are ordered TL, TR, BR, BL to match Transform3D

// dstToSrc maps destination pixel coords to source pixel coords (i.e. the inverse of the visual mapping);
//  supersample is the width of the box filter grid per destination pixel, 0 to choose it automatically
void warpPerspectiveRGBA(const unsigned int* srcPix, int srcw, int srch,
    unsigned int* dstPix, int dstw, int dsth, const Transform3D& dstToSrc,
    int supersample = 0, ThreadPool* pool = NULL);

// convenience wrapper: flatten the quad in srcPix onto the whole of dstPix
void warpQuadRGBA(const unsigned int* srcPix, int srcw, int srch,
    unsigned int* dstPix, int dstw, int dsth, const Point quad[4], ThreadPool* pool = NULL);

// output size for a document quad, preserving its approximate aspect ratio, long edge capped at maxdim
void quadOutputSize(const Point quad[4], int maxdim, int* dstw, int* dsth);

// true if the corners form a non-self-intersecting quad wound in the expected direction - the corner drag
//  UI needs this to reject a drag that would turn the quad inside out
bool isConvexQuad(const Point quad[4]);

// --- curved sides, for a page that is not lying flat (a book page, paper on a bumpy surface)
// Each side of the quad may bow in or out, set by its handle: "bend" is how far the handle is off the side
//  along its outward normal (unit-square units, + is outward, 0 is straight) and "shift" where along the side
//  it sits (0 the middle, +-MAX_EDGE_SHIFT toward the side's ends, along +u for top/bottom and +v for
//  left/right).  The curve lives in the *rectified* space - the unit square that unitToQuad(quad) maps onto
//  the photo - and only moves points along the side's normal: offset = bend * edgeBow(t, shift), two parabola
//  halves meeting at the handle with zero slope (one parabola 4t(1-t) when shift is 0), so a shifted peak
//  never slides content along the side.  In the photo it is the homography of that curve, so it keeps the
//  photo's perspective.
// Sides are numbered by their first corner: 0 top (TL-TR), 1 right (TR-BR), 2 bottom (BR-BL), 3 left (BL-TL).
// The warp is a Coons patch of the four sides built in the rectified space and then mapped through the
//  homography: rectified(u, v) = (u, v) + the blended side offsets, photo = H(rectified).  With every bend 0
//  the offsets vanish and this is exactly the plain homography - a Coons patch built in the photo instead
//  would be bilinear there, and lose the perspective of every straight page.
// Every `shift` argument may be NULL (all sides peak in the middle).
static const real MAX_EDGE_BEND = real(0.3);  // beyond this, opposite sides can meet
static const real MAX_EDGE_SHIFT = real(0.4);  // the handle stays in the middle 80% of its side
static const int EDGE_TOP = 0, EDGE_RIGHT = 1, EDGE_BOTTOM = 2, EDGE_LEFT = 3;

bool hasEdgeBends(const real bend[4]);
// a side's normal offset at t in [0, 1] (its own axis, u or v) per unit bend: 0 at both ends, 1 at 0.5 + shift
real edgeBow(real t, real shift);
// the rectified point for (u, v) in the unit square (exactly (u, v) when no side is bent)
Point bentUnitPoint(const real bend[4], const real shift[4], real u, real v);
// where a side's handle is in the photo
Point edgeHandlePoint(const Point quad[4], const real bend[4], const real shift[4], int edge);
// the bend and shift that put a side's handle at `point` (clamped to +-MAX_EDGE_BEND, +-MAX_EDGE_SHIFT);
//  false, leaving both alone, if the point is past the photo's horizon
bool edgeHandleForPoint(const Point quad[4], int edge, Point point, real* bend, real* shift);
// the closed outline in the photo, starting and ending at TL, samplesPerEdge segments per side
void bentQuadOutline(const Point quad[4], const real bend[4], const real shift[4], int samplesPerEdge,
    std::vector<Point>* outline);
// quadOutputSize measured along the curved sides (identical to it when no side is bent)
void bentQuadOutputSize(const Point quad[4], const real bend[4], const real shift[4], int maxdim,
    int* dstw, int* dsth);
// flatten the region bounded by the four (possibly curved) sides onto the whole of dstPix; always takes the
//  per-pixel path (warpQuadRGBA is faster for straight sides and gives the same pixels, within rounding);
//  supersample as warpPerspectiveRGBA
void warpBentQuadRGBA(const unsigned int* srcPix, int srcw, int srch,
    unsigned int* dstPix, int dstw, int dsth, const Point quad[4], const real bend[4], const real shift[4],
    int supersample = 0, ThreadPool* pool = NULL);
