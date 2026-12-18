#include "imageenhance.h"

#include <stdint.h>
#include <string.h>
#include <algorithm>
#include <cmath>
#include <limits>

// Paper background estimate (estimatePaperBackground), all in grid cells:
static const int GRID_CELLS = 512;          // cells along the long side; ~4 px each on a 2200 px scan
// The closing removes every dark mark narrower than its window (2*32+1 cells, ~1/8 of the page): text,
//  marker, a filled box, a small printed photo.  It does not blur what it keeps - any dark area larger
//  than the window, such as a shadow, keeps its edge exactly - so the radius can be large.  At 5 cells
//  (~45 px) a marker blob or a printed photo survived as "paper" and was bleached white.
static const int CLOSING_RADIUS = GRID_CELLS/16;
static const int SMALL_CLOSING_RADIUS = 4;  // the first, text-removing step of the closing (see below)
static const int ENVELOPE_FRACTION = 4;     // look this fraction of the long side away for lit paper when
                                            //  judging a dark area (a printed photo can be half the page)
static const float DARK_FRACTION = 0.4f;    // darker than this times the lit paper around it is not paper
static const float TINTED_DARK_FRACTION = 0.8f;  // with a picked paper color: an area of another tint is content
                                            //  when darker than this times the paper just across its border
static const int TINT_BORDER_STEP = 3;      // cells across a tint border compared (past the opening's soft edge)
static const int TINT_GAP_RADIUS = 2;       // untinted gaps this narrow inside tinted areas are mixtures, not paper
static const int SMOOTH_RADIUS = 2;         // box blur, twice, after the closing
static const int CHROMA_RADIUS = 16;        // the paper's color (lamp cast) changes slowly
static const float PAPER_CHROMA_TOLERANCE = 0.12f;  // channel ratio this far from the page's typical paper
                                            //  color is not plain paper (it is ink or highlighter)
// whitenPaper, on darkness 255 - value:
static const float KNEE_START = 10;         // below this, darkness is paper noise and goes to white
static const float KNEE_END = 40;           // above this, darkness is kept (then scaled by the ink gain)
static const float INK_TARGET = 235;        // the darkest ink is stretched to this darkness...
static const float MAX_INK_GAIN = 1.8f;     // ...but never by more than this, so a blank page stays blank
// binarizeDocument:
static const int BINARIZE_CELLS = 140;      // cells along the long side for the local darkest ink
static const float INK_FRACTION = 0.5f;     // ink is darker than this fraction of the darkest ink nearby...
static const int HIGHLIGHTER_FRACTION = 300;  // marks wider than 2/300 of the long side are highlighter...
static const int EDGE_GROW = 2;             // px the highlighter mask grows past the opening, over the sharpening ridge
static const float HIGHLIGHTER_OVERSHOOT = 1.3f;  // and is subtracted this many times, for the ridge's overshoot
static const int WEAK_REACH = 4;           // px around found ink where only the full threshold counts (a stroke's soft edge)
static const int HIGHLIGHTER_FULL = 80;   // ...if no darker than this (highlighters: yellow ~30, pink ~60, blue ~80)...
static const int HIGHLIGHTER_NONE = 100;   // ...and not at all from this darkness on (a red fill is ~100)
static const float TEXT_SHARPEN = 1.0f;     // unsharp amount for color and greyscale
static const float MAX_INK_THRESHOLD = 85;  // ...or than this: a thin colored line beside black text is ink too
static const float MIN_INK_DARKNESS = 12;   // nothing lighter is ever ink...
static const float NOISE_SIGMAS = 3.0f;     // ...nor anything within this many paper noise sigmas of the paper...
static const float MAX_INK_FLOOR = 60;      // ...though that floor never rises above this
static const int PAPER_DARKNESS = 32;       // darker than this is not paper, for the noise measurement

static unsigned char clampToByte(float value)
{
  return (unsigned char)(value < 0 ? 0 : (value > 255 ? 255 : value + 0.5f));
}

static unsigned char lumaOf(const unsigned char* pixel)
{
  // Rec. 601 luma, the usual weighting for perceived brightness
  return (unsigned char)((pixel[0]*77 + pixel[1]*150 + pixel[2]*29) >> 8);
}

// grid helpers: a float grid of gridWidth x gridHeight, windows clipped at the edges

// Max (or min) over a window of 2*radius+1 along one line of count values, stride apart, in O(1) per value
//  whatever the radius (van Herk / Gil-Werman): split the padded line into blocks of the window's length;
//  any window then spans the tail of one block and the head of the next, so its extreme is the extreme
//  of a running suffix and a running prefix.  The padding is neutral, which clips the window at the ends.
template<bool takeMax, typename T> static T pickExtreme(T a, T b) { return takeMax ? std::max(a, b) : std::min(a, b); }

// Both passes treat a "value" as a run of `span` consecutive elements, so the vertical pass runs along
//  whole rows at a time (cache friendly, and the compiler vectorizes the inner loops) rather than down
//  columns.  The horizontal pass is the same with span 1.
template<bool takeMax, typename T>
static void extremeAlongLines(T* data, int count, int span, size_t stride, int radius, T neutral,
    std::vector<T>& prefix, std::vector<T>& suffix)
{
  const int window = 2*radius + 1;
  int paddedCount = ((count + 2*radius + window - 1)/window)*window;
  prefix.resize(size_t(paddedCount)*span);
  suffix.resize(size_t(paddedCount)*span);
  std::vector<T> neutralRun(span, neutral);
  auto source = [&](int padded) -> const T* {
    int index = padded - radius;
    return index >= 0 && index < count ? data + size_t(index)*stride : neutralRun.data();
  };
  for(int blockStart = 0; blockStart < paddedCount; blockStart += window) {
    std::copy(source(blockStart), source(blockStart) + span, &prefix[size_t(blockStart)*span]);
    for(int ii = blockStart + 1; ii < blockStart + window; ++ii) {
      const T* in = source(ii);
      const T* before = &prefix[size_t(ii - 1)*span];
      T* out = &prefix[size_t(ii)*span];
      for(int jj = 0; jj < span; ++jj)
        out[jj] = pickExtreme<takeMax>(before[jj], in[jj]);
    }
    int blockEnd = blockStart + window - 1;
    std::copy(source(blockEnd), source(blockEnd) + span, &suffix[size_t(blockEnd)*span]);
    for(int ii = blockEnd - 1; ii >= blockStart; --ii) {
      const T* in = source(ii);
      const T* after = &suffix[size_t(ii + 1)*span];
      T* out = &suffix[size_t(ii)*span];
      for(int jj = 0; jj < span; ++jj)
        out[jj] = pickExtreme<takeMax>(after[jj], in[jj]);
    }
  }
  // the window for value ii covers padded[ii .. ii + window - 1]
  for(int ii = 0; ii < count; ++ii) {
    const T* head = &suffix[size_t(ii)*span];
    const T* tail = &prefix[size_t(ii + window - 1)*span];
    T* out = data + size_t(ii)*stride;
    for(int jj = 0; jj < span; ++jj)
      out[jj] = pickExtreme<takeMax>(head[jj], tail[jj]);
  }
}

// max (takeMax) or min over a (2*radius+1) square around every element, clipped at the edges
template<typename T>
static void slidingExtreme(std::vector<T>& grid, int gridWidth, int gridHeight, int radius, bool takeMax)
{
  std::vector<T> prefix, suffix;
  T neutral = takeMax ? std::numeric_limits<T>::lowest() : std::numeric_limits<T>::max();
  for(int y = 0; y < gridHeight; ++y) {
    T* row = &grid[size_t(y)*gridWidth];
    if(takeMax) extremeAlongLines<true>(row, gridWidth, 1, 1, radius, neutral, prefix, suffix);
    else extremeAlongLines<false>(row, gridWidth, 1, 1, radius, neutral, prefix, suffix);
  }
  if(takeMax) extremeAlongLines<true>(grid.data(), gridHeight, gridWidth, gridWidth, radius, neutral, prefix, suffix);
  else extremeAlongLines<false>(grid.data(), gridHeight, gridWidth, gridWidth, radius, neutral, prefix, suffix);
}

static void boxBlurGrid(std::vector<float>& grid, int gridWidth, int gridHeight, int radius)
{
  std::vector<float> pass(grid.size());
  std::vector<double> prefix(size_t(std::max(gridWidth, gridHeight)) + 1);
  for(int y = 0; y < gridHeight; ++y) {
    for(int x = 0; x < gridWidth; ++x)
      prefix[x + 1] = prefix[x] + grid[size_t(y)*gridWidth + x];
    for(int x = 0; x < gridWidth; ++x) {
      int first = std::max(0, x - radius), last = std::min(gridWidth - 1, x + radius);
      pass[size_t(y)*gridWidth + x] = float((prefix[last + 1] - prefix[first])/(last - first + 1));
    }
  }
  for(int x = 0; x < gridWidth; ++x) {
    for(int y = 0; y < gridHeight; ++y)
      prefix[y + 1] = prefix[y] + pass[size_t(y)*gridWidth + x];
    for(int y = 0; y < gridHeight; ++y) {
      int first = std::max(0, y - radius), last = std::min(gridHeight - 1, y + radius);
      grid[size_t(y)*gridWidth + x] = float((prefix[last + 1] - prefix[first])/(last - first + 1));
    }
  }
}

// weighted average of values over a box, where weights > 0 (normalized convolution); cells with no weighted
//  neighbour get fallback
static void weightedBlurGrid(std::vector<float>& values, const std::vector<float>& weights,
    int gridWidth, int gridHeight, int radius, float fallback)
{
  std::vector<float> weighted(values.size()), weightSum = weights;
  for(size_t ii = 0; ii < values.size(); ++ii)
    weighted[ii] = values[ii]*weights[ii];
  boxBlurGrid(weighted, gridWidth, gridHeight, radius);
  boxBlurGrid(weightSum, gridWidth, gridHeight, radius);
  for(size_t ii = 0; ii < values.size(); ++ii)
    values[ii] = weightSum[ii] > 1e-3f ? weighted[ii]/weightSum[ii] : fallback;
}

// Fills the cells without weight from those with it, however far away (push-pull): the weighted cells are
//  summed down a pyramid of halvings until every cell of a level has some weight, and each finer level then
//  takes its own average where it has weight and the coarser level's, bilinearly upsampled, where it has
//  none.  Unlike weightedBlurGrid it has no reach to fall off: a large area far from any weight gets a smooth
//  extension of the nearest weighted values, not a constant past a hard edge.  Weighted cells keep their value.
static void pushPullFill(std::vector<float>& values, const std::vector<float>& weights, int gridWidth,
    int gridHeight, float fallback)
{
  struct Level { int width, height; std::vector<float> sum, weight; };
  std::vector<Level> levels(1);
  levels[0].width = gridWidth;
  levels[0].height = gridHeight;
  levels[0].weight = weights;
  levels[0].sum.resize(values.size());
  for(size_t ii = 0; ii < values.size(); ++ii)
    levels[0].sum[ii] = values[ii]*weights[ii];
  while(levels.back().width > 1 || levels.back().height > 1) {
    Level coarse;
    const Level& fine = levels.back();
    coarse.width = (fine.width + 1)/2;
    coarse.height = (fine.height + 1)/2;
    coarse.sum.assign(size_t(coarse.width)*coarse.height, 0.0f);
    coarse.weight.assign(coarse.sum.size(), 0.0f);
    for(int y = 0; y < fine.height; ++y) {
      for(int x = 0; x < fine.width; ++x) {
        size_t from = size_t(y)*fine.width + x, to = size_t(y/2)*coarse.width + x/2;
        coarse.sum[to] += fine.sum[from];
        coarse.weight[to] += fine.weight[from];
      }
    }
    levels.push_back(std::move(coarse));
  }
  // pull: the coarsest level is one cell, the weighted mean of everything
  std::vector<float> filled(1, levels.back().weight[0] > 1e-3f ? levels.back().sum[0]/levels.back().weight[0] : fallback);
  for(int level = int(levels.size()) - 2; level >= 0; --level) {
    const Level& fine = levels[level];
    const Level& coarse = levels[level + 1];
    std::vector<float> finer(size_t(fine.width)*fine.height);
    for(int y = 0; y < fine.height; ++y) {
      // the fine cell's center in coarse cells, clamped for the bilinear lookup
      float coarseY = std::max(0.0f, std::min(float(coarse.height - 1), (y + 0.5f)/2 - 0.5f));
      int top = int(coarseY), bottom = std::min(coarse.height - 1, top + 1);
      float fracY = coarseY - top;
      for(int x = 0; x < fine.width; ++x) {
        float coarseX = std::max(0.0f, std::min(float(coarse.width - 1), (x + 0.5f)/2 - 0.5f));
        int left = int(coarseX), right = std::min(coarse.width - 1, left + 1);
        float fracX = coarseX - left;
        float upper = filled[size_t(top)*coarse.width + left]*(1 - fracX) + filled[size_t(top)*coarse.width + right]*fracX;
        float lower = filled[size_t(bottom)*coarse.width + left]*(1 - fracX) + filled[size_t(bottom)*coarse.width + right]*fracX;
        float upsampled = upper*(1 - fracY) + lower*fracY;
        size_t cell = size_t(y)*fine.width + x;
        // confidence: a whole weighted cell's worth of weight in this block is enough to trust its own mean
        float confidence = std::min(1.0f, fine.weight[cell]);
        float own = fine.weight[cell] > 1e-3f ? fine.sum[cell]/fine.weight[cell] : upsampled;
        finer[cell] = confidence*own + (1 - confidence)*upsampled;
      }
    }
    filled.swap(finer);
  }
  values.swap(filled);
}

// Bilinear interpolation of a coarse grid (channels values per cell, cell centers at (cell + 0.5)*cellSize)
//  back to full size, one image row at a time.  The horizontal indices and weights are the same for every
//  row, so they are worked out once.
struct GridInterpolator {
  const std::vector<float>& grid;
  int gridWidth, gridHeight, cellSize, channels, width;
  std::vector<int> leftCell;
  std::vector<float> rightWeight;
  std::vector<float> gridRow;

  GridInterpolator(const std::vector<float>& values, int gw, int gh, int cell, int nChannels, int imageWidth)
      : grid(values), gridWidth(gw), gridHeight(gh), cellSize(cell), channels(nChannels), width(imageWidth),
        leftCell(imageWidth), rightWeight(imageWidth), gridRow(size_t(gw)*nChannels)
  {
    for(int x = 0; x < width; ++x) {
      float gridX = (x + 0.5f)/cellSize - 0.5f;
      int left = std::max(0, std::min(gridWidth - 1, int(std::floor(gridX))));
      leftCell[x] = left;
      rightWeight[x] = left + 1 < gridWidth ? std::max(0.0f, std::min(1.0f, gridX - left)) : 0.0f;
    }
  }

  // out gets channels floats per pixel
  void row(int y, float* out)
  {
    float gridY = (y + 0.5f)/cellSize - 0.5f;
    int top = std::max(0, std::min(gridHeight - 1, int(std::floor(gridY))));
    int bottom = std::min(gridHeight - 1, top + 1);
    float fracY = std::max(0.0f, std::min(1.0f, gridY - top));
    const float* topRow = &grid[size_t(top)*gridWidth*channels];
    const float* bottomRow = &grid[size_t(bottom)*gridWidth*channels];
    for(size_t ii = 0; ii < gridRow.size(); ++ii)
      gridRow[ii] = topRow[ii] + (bottomRow[ii] - topRow[ii])*fracY;
    for(int x = 0; x < width; ++x) {
      const float* leftValues = &gridRow[size_t(leftCell[x])*channels];
      const float* rightValues = rightWeight[x] > 0 ? leftValues + channels : leftValues;
      for(int channel = 0; channel < channels; ++channel)
        out[x*channels + channel] = leftValues[channel] + (rightValues[channel] - leftValues[channel])*rightWeight[x];
    }
  }
};

void estimatePaperBackground(const unsigned int* pixels, int width, int height, PaperBackground& background,
    const PaperColor& paperColor)
{
  int cellSize = std::max(1, (std::max(width, height) + GRID_CELLS - 1)/GRID_CELLS);
  int gridWidth = (width + cellSize - 1)/cellSize, gridHeight = (height + cellSize - 1)/cellSize;
  size_t nCells = size_t(gridWidth)*gridHeight;
  background.gridWidth = gridWidth;
  background.gridHeight = gridHeight;
  background.cellSize = cellSize;

  // 1. mean color of each cell
  std::vector<float> means(nCells*3, 0.0f);
  std::vector<int> counts(nCells, 0);
  const unsigned char* bytes = (const unsigned char*)pixels;
  for(int y = 0; y < height; ++y) {
    size_t cellRow = size_t(y/cellSize)*gridWidth;
    const unsigned char* pixel = bytes + size_t(y)*width*4;
    for(int cellX = 0, x = 0; cellX < gridWidth; ++cellX) {
      // integer sums over the cell's run of this row, then one float add per cell
      int red = 0, green = 0, blue = 0, end = std::min(width, x + cellSize), run = end - x;
      for(; x < end; ++x, pixel += 4) { red += pixel[0];  green += pixel[1];  blue += pixel[2]; }
      size_t cell = cellRow + cellX;
      means[cell*3] += red;  means[cell*3 + 1] += green;  means[cell*3 + 2] += blue;
      counts[cell] += run;
    }
  }
  // 2. brightness as the brightest channel, not luma: a highlighter absorbs one or two channels but leaves
  //  the brightest one at paper level, so it is not mistaken for a shadow and bleached
  std::vector<float> brightness(nCells);
  for(size_t cell = 0; cell < nCells; ++cell) {
    float* mean = &means[cell*3];
    for(int channel = 0; channel < 3; ++channel)
      mean[channel] /= std::max(1, counts[cell]);
    float maxChannel = std::max(mean[0], std::max(mean[1], mean[2]));
    brightness[cell] = maxChannel;
  }
  // 2b. with a picked paper color: cells of another tint are content (a picture, a colored block, a
  //  section of colored paper), however bright.  Only large areas count - an opening (min, then max)
  //  takes out anything narrower than the small closing's window, so a stroke of blue ink or a highlighted
  //  word stays with the paper and is handled as ink, as without a pick.  (Ink close enough to be joined by
  //  the gap closing below becomes an area of its own: as bright as the paper once its ink is closed away,
  //  it is judged colored paper in 3b, which changes nothing but where its tint is read.)
  std::vector<float> otherTint;
  float pickedRatio[3] = {1, 1, 1};
  if(paperColor.picked) {
    float pickedMax = std::max(1.0f, std::max(paperColor.rgb[0], std::max(paperColor.rgb[1], paperColor.rgb[2])));
    for(int channel = 0; channel < 3; ++channel)
      pickedRatio[channel] = paperColor.rgb[channel]/pickedMax;
    otherTint.assign(nCells, 0.0f);
    for(size_t cell = 0; cell < nCells; ++cell) {
      if(brightness[cell] <= 16)
        continue;  // too dark to have a tint; the brightness test below decides these
      for(int channel = 0; channel < 3; ++channel) {
        if(std::abs(means[cell*3 + channel]/brightness[cell] - pickedRatio[channel]) >= PAPER_CHROMA_TOLERANCE)
          otherTint[cell] = 1.0f;
      }
    }
    // first a closing (max, then min) for the opposite mistake: where two tints meet (a yellow note on pink
    //  paper) a cell that mixes them can land on the paper's tint.  Taken for paper, its tint spread into the
    //  paper estimate around it, and the pink beside the note came out white
    slidingExtreme(otherTint, gridWidth, gridHeight, TINT_GAP_RADIUS, true);
    slidingExtreme(otherTint, gridWidth, gridHeight, TINT_GAP_RADIUS, false);
    slidingExtreme(otherTint, gridWidth, gridHeight, SMALL_CLOSING_RADIUS, false);
    slidingExtreme(otherTint, gridWidth, gridHeight, SMALL_CLOSING_RADIUS, true);
  }
  // 3. closing (max, then min): ink is narrower than the window, so it disappears; a shadow is wider, so
  //  it stays - and keeps its edge where it was, which no blur does
  //  Done in two steps because a window clipped at the image edge biases a closing upward there (on a
  //  light falloff toward the edge, by the whole falloff across the radius - a grey band 1/16 of the page
  //  wide).  A small closing first takes out the text; the result is then extended past the edges by
  //  linear extrapolation, which a closing leaves exactly as it is, for the large closing.
  std::vector<float> paper = brightness;
  slidingExtreme(paper, gridWidth, gridHeight, SMALL_CLOSING_RADIUS, true);
  slidingExtreme(paper, gridWidth, gridHeight, SMALL_CLOSING_RADIUS, false);
  {
    const int pad = CLOSING_RADIUS;
    int paddedWidth = gridWidth + 2*pad, paddedHeight = gridHeight + 2*pad;
    std::vector<float> padded(size_t(paddedWidth)*paddedHeight);
    // extrapolate the value at distance k outside from the one k inside: 2*edge - inside.  Capped at the
    //  edge value, because falling away from the edge needs no extrapolation (a closing keeps a slope
    //  that falls outward exact with flat padding) and would otherwise invent paper brighter than any seen
    auto extrapolate = [](float edge, float inside) { return std::min(edge, 2*edge - inside); };
    for(int y = 0; y < gridHeight; ++y) {
      const float* row = &paper[size_t(y)*gridWidth];
      float* paddedRow = &padded[size_t(y + pad)*paddedWidth];
      for(int x = 0; x < gridWidth; ++x)
        paddedRow[x + pad] = row[x];
      for(int k = 1; k <= pad; ++k) {
        paddedRow[pad - k] = extrapolate(row[0], row[std::min(gridWidth - 1, k)]);
        paddedRow[pad + gridWidth - 1 + k] = extrapolate(row[gridWidth - 1], row[std::max(0, gridWidth - 1 - k)]);
      }
    }
    for(int x = 0; x < paddedWidth; ++x) {
      float top = padded[size_t(pad)*paddedWidth + x], bottom = padded[size_t(pad + gridHeight - 1)*paddedWidth + x];
      for(int k = 1; k <= pad; ++k) {
        float insideTop = padded[size_t(pad + std::min(gridHeight - 1, k))*paddedWidth + x];
        float insideBottom = padded[size_t(pad + std::max(0, gridHeight - 1 - k))*paddedWidth + x];
        padded[size_t(pad - k)*paddedWidth + x] = extrapolate(top, insideTop);
        padded[size_t(pad + gridHeight - 1 + k)*paddedWidth + x] = extrapolate(bottom, insideBottom);
      }
    }
    slidingExtreme(padded, paddedWidth, paddedHeight, CLOSING_RADIUS, true);
    slidingExtreme(padded, paddedWidth, paddedHeight, CLOSING_RADIUS, false);
    for(int y = 0; y < gridHeight; ++y) {
      for(int x = 0; x < gridWidth; ++x)
        paper[size_t(y)*gridWidth + x] = padded[size_t(y + pad)*paddedWidth + x + pad];
    }
  }
  // 3b. with a picked paper color, each connected area of another tint is either content (a picture: darker
  //  than the paper right across its border) or colored paper (as bright as the paper beside it).  Colored
  //  paper's brightest channel follows the light as white paper's does - only its tint differs, and step 6
  //  takes the tint from the pick - and it is often most of the page, where a fill could only guess the light.
  //  A picture would be brightened to paper as if it were in shadow, so it is filled from the paper around it.
  //  Decided at the border, not against paper further away: light changes smoothly, so across a border it is
  //  the same on both sides, while a lamp's falloff over the page can be as large as a picture's darkness.
  std::vector<char> tintedContent;
  if(!otherTint.empty()) {
    tintedContent.assign(nCells, 0);
    std::vector<int> area(nCells, -1);
    std::vector<size_t> members, pending;
    std::vector<float> borderRatios;
    const int stepX[4] = {1, -1, 0, 0}, stepY[4] = {0, 0, 1, -1};
    int areaCount = 0;
    for(size_t start = 0; start < nCells; ++start) {
      if(otherTint[start] == 0 || area[start] >= 0)
        continue;
      members.clear();
      borderRatios.clear();
      pending.assign(1, start);
      area[start] = areaCount;
      while(!pending.empty()) {
        size_t cell = pending.back();
        pending.pop_back();
        members.push_back(cell);
        int x = int(cell % gridWidth), y = int(cell / gridWidth);
        for(int dir = 0; dir < 4; ++dir) {
          int nextX = x + stepX[dir], nextY = y + stepY[dir];
          if(nextX >= 0 && nextY >= 0 && nextX < gridWidth && nextY < gridHeight) {
            size_t next = size_t(nextY)*gridWidth + nextX;
            if(otherTint[next] > 0 && area[next] < 0) {
              area[next] = areaCount;
              pending.push_back(next);
            }
          }
          int acrossX = x + TINT_BORDER_STEP*stepX[dir], acrossY = y + TINT_BORDER_STEP*stepY[dir];
          if(acrossX >= 0 && acrossY >= 0 && acrossX < gridWidth && acrossY < gridHeight) {
            size_t across = size_t(acrossY)*gridWidth + acrossX;
            if(otherTint[across] == 0 && paper[across] > 16)
              borderRatios.push_back(paper[cell]/paper[across]);
          }
        }
      }
      // no plain paper beside it (it fills the photo): nothing to fill it from, so it shows the light
      bool content = false;
      if(!borderRatios.empty()) {
        std::nth_element(borderRatios.begin(), borderRatios.begin() + borderRatios.size()/2, borderRatios.end());
        content = borderRatios[borderRatios.size()/2] < TINTED_DARK_FRACTION;
      }
      for(size_t cell : members)
        tintedContent[cell] = content;
      ++areaCount;
    }
  }
  // 4. anything much darker than the lit paper around it (a printed photo, a filled box, a strip of desk
  //  at the edge) is not paper at all: fill it in from the paper around it, so it keeps its own darkness
  // The envelope (lit paper nearby) is a max over a quarter of the page, taken on a 4x coarser grid
  //  so that the window's cost does not matter.
  const int pool = 4;
  int poolWidth = (gridWidth + pool - 1)/pool, poolHeight = (gridHeight + pool - 1)/pool;
  std::vector<float> envelope(size_t(poolWidth)*poolHeight, 0.0f);
  for(int y = 0; y < gridHeight; ++y) {
    for(int x = 0; x < gridWidth; ++x) {
      float& pooled = envelope[size_t(y/pool)*poolWidth + x/pool];
      pooled = std::max(pooled, paper[size_t(y)*gridWidth + x]);
    }
  }
  int envelopeRadius = std::max(gridWidth, gridHeight)/ENVELOPE_FRACTION;
  slidingExtreme(envelope, poolWidth, poolHeight, std::max(1, envelopeRadius/pool), true);
  std::vector<float> isPaper(nCells);
  double paperSum = 0;
  size_t nPaper = 0;
  for(int y = 0; y < gridHeight; ++y) {
    for(int x = 0; x < gridWidth; ++x) {
      size_t cell = size_t(y)*gridWidth + x;
      float litPaper = envelope[size_t(y/pool)*poolWidth + x/pool];
      bool content = !tintedContent.empty() && tintedContent[cell];
      isPaper[cell] = !content && litPaper > 16 && paper[cell] >= DARK_FRACTION*litPaper ? 1.0f : 0.0f;
      if(isPaper[cell] > 0) { paperSum += paper[cell];  ++nPaper; }
    }
  }
  float globalPaper = nPaper ? float(paperSum/nPaper) : 255.0f;
  if(nPaper < nCells) {
    std::vector<float> filled = paper;
    // with a pick, content can cover most of the page (colored paper, a full page photo), far beyond the
    //  automatic fill's reach, so the fill must reach the nearest paper from anywhere (pushPullFill).
    //  Automatic keeps the windowed fill it was tuned with
    if(paperColor.picked)
      pushPullFill(filled, isPaper, gridWidth, gridHeight, globalPaper);
    else
      weightedBlurGrid(filled, isPaper, gridWidth, gridHeight, envelopeRadius, globalPaper);
    for(size_t cell = 0; cell < nCells; ++cell) {
      if(isPaper[cell] == 0)
        paper[cell] = filled[cell];
    }
  }
  // 5. a light smoothing, or the closing's cell steps would show
  boxBlurGrid(paper, gridWidth, gridHeight, SMOOTH_RADIUS);
  boxBlurGrid(paper, gridWidth, gridHeight, SMOOTH_RADIUS);
  // 6. the paper's color, as each channel's ratio to the brightest, smoothed widely: a lamp's color cast
  //  varies slowly.  Only cells near the page's typical paper color count - the median over all bright
  //  cells, since paper is most of a page - so ink and highlighter cannot tint the estimate.  (A fixed
  //  saturation limit does not work: a warm lamp makes the paper itself as saturated as pink highlighter.)
  std::vector<float> ratios[3];
  float typicalRatio[3] = {1, 1, 1};
  std::vector<bool> isBright(nCells);
  for(size_t cell = 0; cell < nCells; ++cell)
    isBright[cell] = brightness[cell] > 16 && brightness[cell] >= 0.85f*paper[cell];
  for(int channel = 0; channel < 3; ++channel) {
    ratios[channel].resize(nCells);
    std::vector<float> brightRatios;
    for(size_t cell = 0; cell < nCells; ++cell) {
      ratios[channel][cell] = brightness[cell] > 1 ? means[cell*3 + channel]/brightness[cell] : 1;
      if(isBright[cell])
        brightRatios.push_back(ratios[channel][cell]);
    }
    if(paperColor.picked)
      typicalRatio[channel] = pickedRatio[channel];  // known, rather than the majority's
    else if(!brightRatios.empty()) {
      std::nth_element(brightRatios.begin(), brightRatios.begin() + brightRatios.size()/2, brightRatios.end());
      typicalRatio[channel] = brightRatios[brightRatios.size()/2];
    }
  }
  std::vector<float> paperWeight(nCells);
  for(size_t cell = 0; cell < nCells; ++cell) {
    bool plain = isBright[cell] && (otherTint.empty() || otherTint[cell] == 0);
    for(int channel = 0; channel < 3 && plain; ++channel)
      plain = std::abs(ratios[channel][cell] - typicalRatio[channel]) < PAPER_CHROMA_TOLERANCE;
    paperWeight[cell] = plain ? 1.0f : 0.0f;
  }
  background.rgb.assign(nCells*3, 0.0f);
  for(int channel = 0; channel < 3; ++channel) {
    weightedBlurGrid(ratios[channel], paperWeight, gridWidth, gridHeight, CHROMA_RADIUS, typicalRatio[channel]);
    for(size_t cell = 0; cell < nCells; ++cell)
      background.rgb[cell*3 + channel] = paper[cell]*std::max(0.3f, std::min(1.0f, ratios[channel][cell]));
  }
}

PaperColor samplePaperColor(const unsigned int* pixels, int width, int height, int x, int y, int radius)
{
  PaperColor sample;
  if(!pixels || x < 0 || y < 0 || x >= width || y >= height)
    return sample;
  const unsigned char* bytes = (const unsigned char*)pixels;
  std::vector<unsigned char> values[3];
  for(int sampleY = std::max(0, y - radius); sampleY <= std::min(height - 1, y + radius); ++sampleY) {
    for(int sampleX = std::max(0, x - radius); sampleX <= std::min(width - 1, x + radius); ++sampleX) {
      const unsigned char* pixel = bytes + (size_t(sampleY)*width + sampleX)*4;
      for(int channel = 0; channel < 3; ++channel)
        values[channel].push_back(pixel[channel]);
    }
  }
  for(int channel = 0; channel < 3; ++channel) {
    std::nth_element(values[channel].begin(), values[channel].begin() + values[channel].size()/2, values[channel].end());
    sample.rgb[channel] = values[channel][values[channel].size()/2];
  }
  sample.picked = true;
  return sample;
}

void flattenIllumination(unsigned int* pixels, int width, int height, bool lumaOnly, const PaperColor& paperColor)
{
  if(!pixels || width <= 0 || height <= 0)
    return;
  PaperBackground background;
  estimatePaperBackground(pixels, width, height, background, paperColor);
  // the gain (255 / paper) is interpolated rather than the paper level, so the per pixel work is a multiply.
  //  Where the paper is near black there is no illumination to divide out, and doing it anyway would
  //  amplify sensor noise into a blown-out mess, hence the floor of 8.
  int nChannels = lumaOnly ? 1 : 3;
  size_t nCells = size_t(background.gridWidth)*background.gridHeight;
  std::vector<float> gains(nCells*nChannels);
  for(size_t cell = 0; cell < nCells; ++cell) {
    const float* paper = &background.rgb[cell*3];
    if(lumaOnly)
      gains[cell] = 255.0f/std::max(8.0f, paper[0]*0.299f + paper[1]*0.587f + paper[2]*0.114f);
    else {
      for(int channel = 0; channel < 3; ++channel)
        gains[cell*3 + channel] = 255.0f/std::max(8.0f, paper[channel]);
    }
  }
  GridInterpolator interpolator(gains, background.gridWidth, background.gridHeight, background.cellSize,
      nChannels, width);
  unsigned char* bytes = (unsigned char*)pixels;
  std::vector<float> rowGains(size_t(width)*nChannels);
  for(int y = 0; y < height; ++y) {
    interpolator.row(y, rowGains.data());
    unsigned char* pixel = bytes + size_t(y)*width*4;
    if(lumaOnly) {
      for(int x = 0; x < width; ++x, pixel += 4)
        pixel[0] = pixel[1] = pixel[2] = clampToByte(lumaOf(pixel)*rowGains[x]);
    }
    else {
      const float* gain = rowGains.data();
      for(int x = 0; x < width; ++x, pixel += 4, gain += 3) {
        pixel[0] = clampToByte(pixel[0]*gain[0]);
        pixel[1] = clampToByte(pixel[1]*gain[1]);
        pixel[2] = clampToByte(pixel[2]*gain[2]);
      }
    }
  }
}

// wide: [1 4 6 4 1]/16 in both directions, close to a Gaussian of sigma 1; otherwise [1 2 1]/4 (sigma 0.7)
static void binomialBlur(const std::vector<unsigned char>& source, std::vector<unsigned char>& blurred,
    int width, int height, bool wide)
{
  const int taps[5] = { wide ? 1 : 0, wide ? 4 : 1, wide ? 6 : 2, wide ? 4 : 1, wide ? 1 : 0 };
  const int shift = wide ? 8 : 4;  // the weights sum to 16 or 4 per direction
  std::vector<uint16_t> pass(source.size());
  std::vector<unsigned char> paddedRow(size_t(width) + 4);  // edge pixels repeated, so no clamping per tap
  for(int y = 0; y < height; ++y) {
    const unsigned char* row = &source[size_t(y)*width];
    std::copy(row, row + width, paddedRow.begin() + 2);
    paddedRow[0] = paddedRow[1] = row[0];
    paddedRow[width + 2] = paddedRow[width + 3] = row[width - 1];
    const unsigned char* centre = paddedRow.data() + 2;
    uint16_t* out = &pass[size_t(y)*width];
    for(int x = 0; x < width; ++x) {
      out[x] = uint16_t(taps[0]*centre[x - 2] + taps[1]*centre[x - 1] + taps[2]*centre[x]
          + taps[3]*centre[x + 1] + taps[4]*centre[x + 2]);
    }
  }
  blurred.resize(source.size());
  for(int y = 0; y < height; ++y) {
    const uint16_t* rows[5];
    for(int dy = -2; dy <= 2; ++dy)
      rows[dy + 2] = &pass[size_t(std::max(0, std::min(height - 1, y + dy)))*width];
    for(int x = 0; x < width; ++x) {
      int sum = taps[0]*rows[0][x] + taps[1]*rows[1][x] + taps[2]*rows[2][x] + taps[3]*rows[3][x]
          + taps[4]*rows[4][x];
      blurred[size_t(y)*width + x] = (unsigned char)((sum + (1 << (shift - 1))) >> shift);
    }
  }
}

void sharpenLuma(unsigned int* pixels, int width, int height, float amount)
{
  if(!pixels || width <= 0 || height <= 0 || amount <= 0)
    return;
  unsigned char* bytes = (unsigned char*)pixels;
  size_t nPixels = size_t(width)*height;
  std::vector<unsigned char> luma(nPixels), blurred;
  for(size_t ii = 0; ii < nPixels; ++ii)
    luma[ii] = lumaOf(bytes + ii*4);
  binomialBlur(luma, blurred, width, height, true);
  // fixed point; the same offset on all three channels changes luma but not hue
  int amountFixed = int(amount*256 + 0.5f);
  auto clampInt = [](int value) { return (unsigned char)(value < 0 ? 0 : (value > 255 ? 255 : value)); };
  for(size_t ii = 0; ii < nPixels; ++ii) {
    int detail = (amountFixed*(int(luma[ii]) - int(blurred[ii])) + 128) >> 8;
    if(detail == 0)
      continue;
    unsigned char* pixel = bytes + ii*4;
    pixel[0] = clampInt(pixel[0] + detail);
    pixel[1] = clampInt(pixel[1] + detail);
    pixel[2] = clampInt(pixel[2] + detail);
  }
}

// soft threshold: 0 below KNEE_START, the identity above KNEE_END, smoothstep blended between - so paper
//  noise vanishes but a light pencil line (darkness ~70) is not touched
static float kneeDarkness(float darkness)
{
  if(darkness <= KNEE_START) return 0;
  if(darkness >= KNEE_END) return darkness;
  float t = (darkness - KNEE_START)/(KNEE_END - KNEE_START);
  return darkness*t*t*(3 - 2*t);
}

void whitenPaper(unsigned int* pixels, int width, int height)
{
  if(!pixels || width <= 0 || height <= 0)
    return;
  unsigned char* bytes = (unsigned char*)pixels;
  size_t nPixels = size_t(width)*height;
  // the ink gain: stretch the darkest ink (95th percentile of clearly-ink darkness) to INK_TARGET, which
  //  restores faded ink and a washed-out photo; bounded, so it cannot turn a blank page's noise into ink
  int histogram[256] = {0};
  size_t nInk = 0;
  for(size_t ii = 0; ii < nPixels; ++ii) {
    const unsigned char* pixel = bytes + ii*4;
    int darkness = 255 - std::min(pixel[0], std::min(pixel[1], pixel[2]));
    if(darkness >= 64) { ++histogram[darkness];  ++nInk; }
  }
  float gain = 1;
  if(nInk > nPixels/500) {
    size_t target = nInk*95/100, cumulative = 0;
    int inkDarkness = 255;
    for(int level = 64; level < 256; ++level) {
      cumulative += histogram[level];
      if(cumulative >= target) { inkDarkness = level; break; }
    }
    gain = std::max(1.0f, std::min(MAX_INK_GAIN, INK_TARGET/std::max(1, inkDarkness)));
  }
  float scaleLut[256];  // darkness -> factor for each channel's darkness
  for(int darkness = 0; darkness < 256; ++darkness)
    scaleLut[darkness] = darkness > 0 ? gain*kneeDarkness(float(darkness))/darkness : 0;
  for(size_t ii = 0; ii < nPixels; ++ii) {
    unsigned char* pixel = bytes + ii*4;
    // darkness of the most absorbed channel decides; all three scale together so hue is kept
    int darkness = 255 - std::min(pixel[0], std::min(pixel[1], pixel[2]));
    float scale = scaleLut[darkness];
    pixel[0] = clampToByte(255 - (255 - pixel[0])*scale);
    pixel[1] = clampToByte(255 - (255 - pixel[1])*scale);
    pixel[2] = clampToByte(255 - (255 - pixel[2])*scale);
  }
}

void toGreyscale(unsigned int* pixels, int width, int height)
{
  if(!pixels || width <= 0 || height <= 0)
    return;
  unsigned char* bytes = (unsigned char*)pixels;
  size_t nPixels = size_t(width)*height;
  for(size_t ii = 0; ii < nPixels; ++ii) {
    unsigned char* pixel = bytes + ii*4;
    pixel[0] = pixel[1] = pixel[2] = lumaOf(pixel);
  }
}

void binarizeDocument(unsigned int* pixels, int width, int height)
{
  if(!pixels || width <= 0 || height <= 0)
    return;
  unsigned char* bytes = (unsigned char*)pixels;
  size_t nPixels = size_t(width)*height;
  // ink darkness from luma, lightly smoothed (jagged JPEG edges would otherwise come out ragged; a wider
  //  blur drops thin pencil) and sharpened in the same step: 2*narrow - wide is a light blur plus an unsharp
  //  mask of amount 1.  Blur takes the peak darkness off thin strokes, and unsharpened they broke up when cut.
  std::vector<unsigned char> darkness(nPixels), smoothed, wide;
  for(size_t ii = 0; ii < nPixels; ++ii)
    darkness[ii] = (unsigned char)(255 - lumaOf(bytes + ii*4));
  binomialBlur(darkness, smoothed, width, height, false);
  binomialBlur(darkness, wide, width, height, true);
  for(size_t ii = 0; ii < nPixels; ++ii)
    smoothed[ii] = (unsigned char)std::max(0, std::min(255, 2*int(smoothed[ii]) - int(wide[ii])));
  // Highlighter is not ink.  It is as dark as pencil in luma, so darkness alone cannot tell them apart
  //  (highlighted text came out in black boxes), and judging by color loses red ink, which is as bright
  //  as paper in its red channel.  Width does tell them apart: a highlighter stroke is several times wider
  //  than any pen line.  The opening (min, then max) of the darkness keeps only marks wider than its
  //  window - the highlighter - and subtracting it leaves the pen lines, including those written over the
  //  highlighter.  Only light wide marks are taken out this way, so a solid black area stays black.
  {
    int radius = std::max(3, std::max(width, height)/HIGHLIGHTER_FRACTION);
    std::vector<unsigned char> wideMarks = smoothed;
    slidingExtreme(wideMarks, width, height, radius, false);
    slidingExtreme(wideMarks, width, height, radius, true);
    // The opening drops the thin ridge the sharpening leaves along a highlighter's edge (it overshoots the
    //  band's level by ~25%).  Under the old noise floor that never showed; the low floor needed for light
    //  pencil turns it into an outline of ink round every highlighted line.  So the mask grows over the ridge
    //  and is taken HIGHLIGHTER_OVERSHOOT times over (only the light-mark ramp below is affected).
    slidingExtreme(wideMarks, width, height, EDGE_GROW, true);
    for(size_t ii = 0; ii < nPixels; ++ii) {
      // a light wide mark is taken out whole; a darker one (a filled box, a colored heading bar) is kept
      //  whole, with a ramp between so that neither edge of the range makes a visible step.  (Capping the
      //  subtraction instead left a red box with its text at a fraction of its darkness, broken up.)
      int wide = wideMarks[ii];
      int highlighter = wide <= HIGHLIGHTER_FULL ? wide
          : (wide >= HIGHLIGHTER_NONE ? 0 : wide*(HIGHLIGHTER_NONE - wide)/(HIGHLIGHTER_NONE - HIGHLIGHTER_FULL));
      smoothed[ii] = (unsigned char)std::max(0, int(smoothed[ii]) - int(highlighter*HIGHLIGHTER_OVERSHOOT));
    }
  }
  // threshold at half the darkest ink nearby: a stroke is cut at its half-contrast edge whatever its
  //  darkness, so pen is not fattened and pencil is not lost (a fixed offset does one or the other)
  int cellSize = std::max(4, std::max(width, height)/BINARIZE_CELLS);
  int gridWidth = (width + cellSize - 1)/cellSize, gridHeight = (height + cellSize - 1)/cellSize;
  // per cell: the darkest value, and the noise of the paper (pixels below PAPER_DARKNESS) for the floor
  size_t nCells = size_t(gridWidth)*gridHeight;
  std::vector<float> darkest(nCells, 0.0f);
  // two small histograms per cell: paper darkness, and the step between horizontal neighbours on paper
  std::vector<uint16_t> levelHistogram(nCells*PAPER_DARKNESS, 0), stepHistogram(nCells*PAPER_DARKNESS, 0);
  for(int y = 0; y < height; ++y) {
    size_t cellRow = size_t(y/cellSize)*gridWidth;
    const unsigned char* row = &smoothed[size_t(y)*width];
    for(int cellX = 0, x = 0; cellX < gridWidth; ++cellX) {
      size_t cell = cellRow + cellX;
      uint16_t* levels = &levelHistogram[cell*PAPER_DARKNESS];
      uint16_t* steps = &stepHistogram[cell*PAPER_DARKNESS];
      unsigned char rowMax = 0;
      for(int end = std::min(width, x + cellSize); x < end; ++x) {
        unsigned char value = row[x];
        rowMax = std::max(rowMax, value);
        if(value < PAPER_DARKNESS) {
          ++levels[value];
          if(x + 1 < width && row[x + 1] < PAPER_DARKNESS)
            ++steps[std::abs(int(row[x + 1]) - int(value))];
        }
      }
      darkest[cell] = std::max(darkest[cell], float(rowMax));
    }
  }
  auto median = [](const uint16_t* histogram, int nBins) {
    int count = 0;
    for(int bin = 0; bin < nBins; ++bin)
      count += histogram[bin];
    for(int bin = 0, cumulative = 0; bin < nBins; ++bin) {
      cumulative += histogram[bin];
      if(cumulative*2 >= count)
        return bin;
    }
    return 0;
  };
  // The floor: a few noise sigmas above the paper, so it is low on clean paper (light pencil survives)
  //  and higher where flattening amplified the noise of a deep shadow.  The noise is measured from steps
  //  between neighbouring pixels, not the spread of levels: in a cell of pencil writing the soft edges of
  //  the strokes are as common as the paper, and their spread lifted the floor over the pencil itself,
  //  but they make only a few large steps among many small ones.  For neighbours with independent noise,
  //  median |step| = 0.954 sigma.  A cell with too little paper to measure takes its neighbours' floor
  //  through the 3x3 max below.
  std::vector<float> floorLevel(nCells, MIN_INK_DARKNESS);
  for(size_t cell = 0; cell < nCells; ++cell) {
    const uint16_t* levels = &levelHistogram[cell*PAPER_DARKNESS];
    int count = 0;
    for(int level = 0; level < PAPER_DARKNESS; ++level)
      count += levels[level];
    if(count < cellSize*cellSize/4)
      continue;
    float sigma = std::max(1.0f, median(&stepHistogram[cell*PAPER_DARKNESS], PAPER_DARKNESS)/0.954f);
    floorLevel[cell] = std::max(MIN_INK_DARKNESS,
        std::min(MAX_INK_FLOOR, median(levels, PAPER_DARKNESS) + NOISE_SIGMAS*sigma));
  }
  slidingExtreme(floorLevel, gridWidth, gridHeight, 1, true);
  slidingExtreme(darkest, gridWidth, gridHeight, 1, true);
  for(size_t cell = 0; cell < nCells; ++cell)
    darkest[cell] = std::max(floorLevel[cell], std::min(MAX_INK_THRESHOLD, INK_FRACTION*darkest[cell]));  // now the threshold
  GridInterpolator interpolator(darkest, gridWidth, gridHeight, cellSize, 1, width);
  GridInterpolator floorInterpolator(floorLevel, gridWidth, gridHeight, cellSize, 1, width);
  std::vector<float> rowThreshold(width), rowFloor(width);
  std::vector<unsigned char> ink(nPixels), weakInk(nPixels);
  for(int y = 0; y < height; ++y) {
    interpolator.row(y, rowThreshold.data());
    floorInterpolator.row(y, rowFloor.data());
    const unsigned char* row = &smoothed[size_t(y)*width];
    unsigned char* inkRow = &ink[size_t(y)*width];
    unsigned char* weakRow = &weakInk[size_t(y)*width];
    for(int x = 0; x < width; ++x) {
      inkRow[x] = row[x] > rowThreshold[x] ? 1 : 0;
      weakRow[x] = row[x] > rowFloor[x] ? 1 : 0;
    }
  }
  // Light pencil beside dark ink (a pen line, black print) is cut at the dark ink's threshold and lost.  The
  //  threshold cannot simply drop there: it is what keeps a pen stroke at its true width.  Instead, anything
  //  above the noise floor that is not part of the soft edge of a stroke already found (within WEAK_REACH px
  //  of it) is ink too, so only pencil clear of the pen's blur survives, not the blur itself.
  {
    std::vector<unsigned char> halo = ink;
    slidingExtreme(halo, width, height, WEAK_REACH, true);
    for(size_t ii = 0; ii < nPixels; ++ii)
      ink[ii] = (ink[ii] || (weakInk[ii] && !halo[ii])) ? 1 : 0;
  }
  // despeckle: a lone ink pixel with no ink around it is noise
  for(int y = 0; y < height; ++y) {
    for(int x = 0; x < width; ++x) {
      size_t index = size_t(y)*width + x;
      bool isInk = ink[index] != 0;
      if(isInk) {
        int neighbours = 0;
        for(int dy = -1; dy <= 1; ++dy) {
          for(int dx = -1; dx <= 1; ++dx) {
            int nx = x + dx, ny = y + dy;
            if((dx || dy) && nx >= 0 && ny >= 0 && nx < width && ny < height)
              neighbours += ink[size_t(ny)*width + nx];
          }
        }
        isInk = neighbours > 0;
      }
      unsigned char* pixel = bytes + index*4;
      pixel[0] = pixel[1] = pixel[2] = isInk ? 0 : 255;
    }
  }
}

void enhanceDocument(unsigned int* pixels, int width, int height, ScanFilter filter, const PaperColor& paperColor)
{
  if(!pixels || width <= 0 || height <= 0)
    return;
  switch(filter) {
  case SCAN_ORIGINAL:
    break;
  case SCAN_COLOR:
    flattenIllumination(pixels, width, height, false, paperColor);
    sharpenLuma(pixels, width, height, TEXT_SHARPEN);
    whitenPaper(pixels, width, height);
    break;
  case SCAN_GREYSCALE:
    flattenIllumination(pixels, width, height, true, paperColor);
    sharpenLuma(pixels, width, height, TEXT_SHARPEN);
    whitenPaper(pixels, width, height);
    break;
  case SCAN_MONO:
    flattenIllumination(pixels, width, height, true, paperColor);
    binarizeDocument(pixels, width, height);
    break;
  }
}

void rotateQuarterTurns(const unsigned int* srcPix, int srcw, int srch, unsigned int* dstPix, int quarterTurns)
{
  if(!srcPix || !dstPix || srcw <= 0 || srch <= 0)
    return;
  int turns = ((quarterTurns % 4) + 4) % 4;  // C's % keeps the sign of the dividend
  if(turns == 0) {
    memcpy(dstPix, srcPix, size_t(srcw)*srch*4);
    return;
  }
  if(turns == 2) {
    for(int y = 0; y < srch; ++y) {
      for(int x = 0; x < srcw; ++x)
        dstPix[size_t(y)*srcw + x] = srcPix[size_t(srch - 1 - y)*srcw + (srcw - 1 - x)];
    }
    return;
  }
  int dstw = srch;  // a quarter turn swaps the axes
  int dsth = srcw;
  for(int y = 0; y < dsth; ++y) {
    for(int x = 0; x < dstw; ++x) {
      dstPix[size_t(y)*dstw + x] = turns == 1 ? srcPix[size_t(srch - 1 - x)*srcw + y]
                                              : srcPix[size_t(x)*srcw + (srcw - 1 - y)];
    }
  }
}
