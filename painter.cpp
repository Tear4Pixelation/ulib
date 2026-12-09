#include <string.h>
#include <climits>
#include <mutex>
#include <memory>
#include <type_traits>

#include "platformutil.h"
#include "painter.h"
#include "path2d.h"
#include "image.h"

#include "fontstash.h"
#ifndef NO_PAINTER_SW
#include "nanovg_sw.h"
#endif
#ifndef NO_PAINTER_GL
typedef uint32_t GLuint;
#include "nanovg_vtex.h"
#include "nanovg_gl_utils.h"
#endif
#ifndef NO_PAINTER_SWU
#include "nanovg_sw_utils.h"
#endif


Painter* Painter::cachingPainter = NULL;
FONScontext* Painter::fontStash = NULL;
std::string Painter::defaultFontFamily;
int Painter::maxCachedBytes = 512*1024*1024;

// NVGcontext for bounds calculation only
static int nullvg__renderCreate(void* uptr) { return 1; }

static NVGcontext* nvgNullCreate(int flags)
{
  NVGparams params;
  memset(&params, 0, sizeof(params));
  params.renderCreate = nullvg__renderCreate;
  params.flags = flags;
  return nvgCreateInternal(&params);
}

static void nvgNullDelete(NVGcontext* ctx)
{
  nvgDeleteInternal(ctx);
}

std::unique_lock<std::mutex> getFonsLock(Painter* p)
{
  static std::mutex fonsMutex;
  if(p->createFlags & Painter::PRIVATE_FONTS || p->createFlags & Painter::NO_TEXT || !(p->createFlags & Painter::MULTITHREAD))
    return std::unique_lock<std::mutex>();
  return std::unique_lock<std::mutex>(fonsMutex);
}

Painter::Painter(int flags, Image* image)
{
  int nvgFlags = NVG_AUTOW_DEFAULT;
  nvgFlags |= (flags & NO_TEXT) ? NVG_NO_FONTSTASH : 0;
  nvgFlags |= (flags & PRIVATE_FONTS) ? 0 : NVG_NO_FONTSTASH;
  nvgFlags |= (flags & SRGB_AWARE) ? NVG_SRGB : 0;
  bool sharefons = !(flags & PRIVATE_FONTS || flags & NO_TEXT);
  if(sharefons && fontStash && fonsInternalParams(fontStash)->flags & FONS_SDF)
    nvgFlags |= NVG_SDF_TEXT;

  if((flags & PAINT_MASK) == PAINT_NULL)
    vg = nvgNullCreate(nvgFlags);
#ifndef NO_PAINTER_GL
  else if((flags & PAINT_MASK) == PAINT_GL) {
    // caching painter is assumed to have same lifetime as GL context
    //nvgFlags |= (flags & CACHE_IMAGES) ? NVGL_DELETE_NO_GL : 0;
    nvgFlags |= (flags & PAINT_DEBUG_GL) ? NVGL_DEBUG : 0;
    vg = nvglCreate(nvgFlags);
  }
#endif
#ifndef NO_PAINTER_SW
  else { //if(flags & PAINT_MASK == PAINT_SW)
    nvgFlags |= (flags & SW_NO_XC) ? 0 : NVGSW_PATHS_XC;
    vg = nvgswCreate(nvgFlags);
  }
#endif

  if(sharefons)
    nvgSetFontStash(vg, fontStash);

#ifndef NO_PAINTER_SWU
  if(flags & SW_BLIT_GL)
    swBlitter = nvgswuCreateBlitter();
#endif

  if((flags & CACHE_IMAGES) && !cachingPainter)
    cachingPainter = this;

  createFlags = flags;
  setTarget(image);
  painterStates.reserve(32);
  painterStates.emplace_back();
  reset();
}

Painter::Painter(NVGcontext* _vg, Image* image) : vg(_vg)
{
  setTarget(image);
  painterStates.reserve(32);
  painterStates.emplace_back();
  reset();
}

void Painter::setTarget(Image* image)
{
  targetImage = image;
  deviceRect = image ? Rect::wh(image->width, image->height) : Rect();
#ifndef NO_PAINTER_GL
  if(image && usesGPU())
    nvgFB = nvgluCreateFramebuffer(vg, image->width, image->height, NVGLU_NO_NVG_IMAGE | (sRGB() ? NVG_IMAGE_SRGB : 0));
  else if(nvgFB) {
    nvgluDeleteFramebuffer(nvgFB);
    nvgFB = NULL;
  }
#endif
}

Painter::~Painter()
{
  if(!vg) {}
  else if(!nvgInternalParams(vg)->userPtr)
    nvgNullDelete(vg);
#ifndef NO_PAINTER_SW
  else if(!usesGPU())
    nvgswDelete(vg);
#endif
#ifndef NO_PAINTER_GL
  else
    nvglDelete(vg);
  if(nvgFB)
    nvgluDeleteFramebuffer(nvgFB);
#endif
#ifndef NO_PAINTER_SWU
  if(swBlitter) {
    nvgswuDeleteBlitter(swBlitter);
    delete targetImage;
  }
#endif
  for(auto& pending : pendingUploads)
    free(pending.second.bytes);
  if(this == cachingPainter)
    cachingPainter = NULL;
}

void Painter::reset()
{
  setTransform(Transform2D());
  setOpacity(1);
  setFillBrush(Brush(Color::BLACK));
  // stroke
  setStrokeBrush(Brush(Color::NONE));
  setStrokeWidth(1);
  setMiterLimit(0);
  setStrokeCap(FlatCap);
  setStrokeJoin(MiterJoin);
  setVectorEffect(NoVectorEffect);
  //Dim strokeDashOffset = 0;
  //std::vector<Dim> strokeDashes;
  // font
  setFontSize(12);
  setFontFamily(defaultFontFamily.c_str());
  //int fontWeight = 400;
  //FontStyle fontStyle = StyleNormal;
  //FontCapitalization fontCaps = MixedCase;
  // other
  setCompOp(CompOp_SrcOver);
  setAntiAlias(true);
  setTextAlign(AlignLeft | AlignBaseline);
  setClipRect(Rect());  // clear scissor
}

void Painter::beginFrame(real pxRatio)
{
  ASSERT(deviceRect.isValid());
  int fbWidth = deviceRect.width(), fbHeight = deviceRect.height();

  // evicting textures added to support Write documents w/ large number of images (e.g. from PDF conversion)
  ++frameCount;
  if(cachedBytes > maxCachedBytes)
    trimImageCache(maxCachedBytes);

#ifndef NO_PAINTER_SW
  if(swBlitter) {
    //bool sizeChanged = (fbWidth != swBlitter->width || fbHeight != swBlitter->height);
    if(!targetImage || targetImage->getWidth() != fbWidth || targetImage->getHeight() != fbHeight) { //sizeChanged) {
      delete targetImage;
      targetImage = new Image(fbWidth, fbHeight);
    }
  }
  // have to set at beginning of frame since each tile has separate command lists for multithreaded case
  if(targetImage && !usesGPU())
    nvgswSetFramebuffer(vg, targetImage->bytes(), targetImage->width, targetImage->height, 0, 8, 16, 24);
#endif
  nvgBeginFrame(vg, fbWidth, fbHeight, pxRatio);
  // nvgBeginFrame resets nanovg state stack, so reset ours too
  ASSERT(painterStates.size() == 1);
  painterStates.resize(1);
  reset();
  if(nvgFB) {
    translate(0, fbHeight);
    scale(1, -1);
  }
}

void Painter::endFrame()
{
  // moved from Painter::beginFrame - nanovg does not make any GL calls until endFrame, so neither should we
#ifdef NO_PAINTER_GL
  nvgEndFrame(vg);
#else
  bool glRender = usesGPU();
  int prevFBO = -1;
  if(nvgFB)
    prevFBO = nvgluBindFramebuffer(nvgFB);

  // setup GL state
  if(glRender)
    nvgluSetViewport(0, 0, int(deviceRect.width()), int(deviceRect.height()));

  // don't clear when drawing to screen to support partial redraw
  if(targetImage && bgColor.isValid()) {
    if(glRender)
      nvgluClear(colorToNVGColor(bgColor));
    else
      targetImage->fill(bgColor.argb());
  }

  nvgEndFrame(vg);

  if(nvgFB) {
    nvgluReadPixels(nvgFB, targetImage->bytes());
    nvgluBindFBO(prevFBO);
  }
#endif
}

void Painter::blitImageToScreen(Rect dirty, bool blend)
{
#ifndef NO_PAINTER_SWU
  if(!swBlitter || !targetImage) return;
  int fbWidth = targetImage->width, fbHeight = targetImage->height;
  nvgswuSetBlend(blend);
  nvgswuBlit(swBlitter, targetImage->bytes(), fbWidth, fbHeight,
      int(dirty.left), int(dirty.top), int(dirty.width()), int(dirty.height()));
#endif
}

bool Painter::usesGPU() const
{
  return nvgInternalParams(vg)->flags & NVG_IS_GPU;
}

bool Painter::sRGB() const
{
  return nvgInternalParams(vg)->flags & NVG_SRGB;
}

#ifdef FONS_WPATH
#include "fileutil.h"
#define FONS_PATH(x) ((const char*)PLATFORM_STR(x))
#else
#define FONS_PATH(x) (x)
#endif

bool Painter::loadFont(const char* name, const char* filename, Painter* painter)
{
  if(painter) return nvgCreateFont(painter->vg, name, FONS_PATH(filename)) != -1;
  if(!fontStash) return false;
  if(fonsAddFont(fontStash, name, FONS_PATH(filename)) == -1) return false;
  if(defaultFontFamily.empty()) defaultFontFamily = name;
  return true;
}

// fallback is name of already loaded font, not filename!
bool Painter::loadFontMem(const char* name, unsigned char* data, int len, Painter* painter)
{
  if(painter) return nvgCreateFontMem(painter->vg, name, data, len, 0) != -1;
  if(!fontStash) return false;
  if(fonsAddFontMem(fontStash, name, data, len, 0) == -1) return false;
  if(defaultFontFamily.empty()) defaultFontFamily = name;
  return true;
}

bool Painter::addFallbackFont(const char* name, const char* fallback, Painter* painter)
{
  if(painter)
    return nvgAddFallbackFont(painter->vg, name, fallback);
  if(fontStash)
    return fonsAddFallbackFont(fontStash,
        fonsGetFontByName(fontStash, name), fonsGetFontByName(fontStash, fallback));
  return false;
}

static void fonsDeleter(FONScontext* fons) { fonsDeleteInternal(fons); };

void Painter::initFontStash(int flags, int pad, float pixdist)
{
  static std::unique_ptr<FONScontext, decltype(&fonsDeleter)> dfltFons(NULL, fonsDeleter);

  FONSparams fonsParams = {0};
  fonsParams.sdfPadding = pad;
  fonsParams.sdfPixelDist = pixdist;
  fonsParams.flags = flags | FONS_ZERO_TOPLEFT;  //FONS_ZERO_TOPLEFT | FONS_DELAY_LOAD | FONS_SUMMED;
  fonsParams.atlasBlockHeight = 0;
  dfltFons.reset(fonsCreateInternal(&fonsParams));
  Painter::fontStash = dfltFons.get();
}

void Painter::save()
{
  nvgSave(vg);
  painterStates.emplace_back(currState());
}

void Painter::restore()
{
  painterStates.pop_back();
  nvgRestore(vg);
}

// transforms

void Painter::setTransform(const Transform2D& tf)
{
  nvgResetTransform(vg);
  transform(tf);
}

void Painter::transform(const Transform2D& tf)
{
  nvgTransform(vg, tf.m[0], tf.m[1], tf.m[2], tf.m[3], tf.m[4], tf.m[5]);
}

Transform2D Painter::getTransform() const
{
  float m[6];
  nvgCurrentTransform(vg, &m[0]);
  return Transform2D(m[0], m[1], m[2], m[3], m[4], m[5]);
}

// PainterState.clipBounds may not be as tight as nanovg's actual scissor (if transform has any rotation) and
//  is always in global coordinate system, whereas rect passed to (set)ClipRect is in local coordinates; clip
//  can only be saved and restored with full save()/restore()
void Painter::setClipRect(const Rect& r)
{
  currState().clipBounds = Rect();
  nvgResetScissor(vg);
  clipRect(r);
}

void Painter::clipRect(Rect r)
{
  if(r.isValid()) {
    Transform2D tf = getTransform();
    // clip rects need to be aligned to pixel boundaries - I think we should do this in nanovg-2 instead
    if(!tf.isRotating())
      r = tf.inverse().mapRect(tf.mapRect(r).round());
    Rect curr = currState().clipBounds;
    currState().clipBounds = curr.isValid() ? curr.rectIntersect(tf.mapRect(r)) : tf.mapRect(r);
    if(createFlags & ALIGN_SCISSOR) {
      r = currState().clipBounds;
      nvgResetTransform(vg);
      nvgScissor(vg, r.left, r.top, r.width(), r.height());
      transform(tf);
    }
    else
      nvgIntersectScissor(vg, r.left, r.top, r.width(), r.height());
  }
}

// consider adding nvgCurrentScissor() to nanovg (won't include rotation however)
Rect Painter::getClipBounds() const
{
  // clipBounds is in global coords, so transform back to local coords
  return currState().clipBounds.isValid() ? getTransform().inverse().mapRect(currState().clipBounds) : Rect();
}

// drawing

void Painter::beginPath()
{
  nvgBeginPath(vg);
}

void Painter::endPath()
{
  bool fill = !currState().fillBrush.isNone();
  if(fill && !currState().strokeUnderFill)
    nvgFill(vg);
  if(!currState().strokeBrush.isNone()) {
    // compensate for multiplication by scale done in nvgStroke() ... w/ nanovg-2 we can now just pass width = 0
    if(currState().strokeEffect == NonScalingStroke)
      nvgStrokeWidth(vg, currState().strokeWidth/getTransform().avgScale());
    nvgStroke(vg);
    if(currState().strokeEffect == NonScalingStroke)
      nvgStrokeWidth(vg, currState().strokeWidth);  // restore
  }
  // nvgStroke restores the flattened path, so the fill reuses it (see setStrokeUnderFill())
  if(fill && currState().strokeUnderFill)
    nvgFill(vg);
}

// TODO: can we decouple Painter and Path better?
void Painter::drawPath(const Path2D& path)
{
  nvgFillRule(vg, path.fillRule == Path2D::EvenOddFill ? NVG_EVENODD : NVG_NONZERO);
  beginPath();
  static_assert(sizeof(Point) == 2*sizeof(double) && std::is_same<real, double>::value, "nvgPolylined needs packed double points");
  int npts = path.size();
  if(path.isSimple()) {
    // no commands: move-to then line-tos (see Path2D::command()) - one bulk append
    if(npts > 0)
      nvgPolylined(vg, &path.points[0].x, npts, 1);
    npts = 0;
  }
  for(int ii = 0; ii < npts; ++ii) {
    Path2D::PathCommand cmd = path.command(ii);
    if(cmd == Path2D::MoveTo || cmd == Path2D::LineTo) {
      // bulk append the run of line-tos (and the move-to that starts it); ~100 Ir/point cheaper than
      //  nvgMoveTo/nvgLineTo per point, same commands
      int jj = ii + 1;
      while(jj < npts && path.command(jj) == Path2D::LineTo) ++jj;
      nvgPolylined(vg, &path.points[ii].x, jj - ii, cmd == Path2D::MoveTo);
      ii = jj - 1;
    }
    else if(path.command(ii) == Path2D::CubicTo) {
      nvgBezierTo(vg, path.point(ii).x, path.point(ii).y,
          path.point(ii+1).x, path.point(ii+1).y, path.point(ii+2).x, path.point(ii+2).y);
      ii += 2;  // skip control points
    }
    else if(path.command(ii) == Path2D::QuadTo) {
      nvgQuadTo(vg, path.point(ii).x, path.point(ii).y, path.point(ii+1).x, path.point(ii+1).y);
      ++ii;  // skip control point
    }
    else if(path.command(ii) == Path2D::ArcTo) {
      real cx = path.point(ii).x;
      real cy = path.point(ii).y;
      real rx = path.point(ii+1).x;
      //Dim ry = path.point(ii+1).y;
      real start = path.point(ii+2).x;
      real sweep = path.point(ii+2).y;
      //if(rx != ry)
      //  logError("nanovg only supports circular arcs!");
      // nvgArc does not actually close the current subpath, so should be ok
      nvgArc(vg, cx, cy, rx, start, start + sweep, sweep < 0 ? NVG_CCW : NVG_CW);
      ii += 2;  // skip control points
    }
  }
  endPath();
  nvgFillRule(vg, NVG_NONZERO);
}

void Painter::drawLine(const Point& a, const Point& b)
{
  beginPath();
  nvgMoveTo(vg, a.x, a.y);
  nvgLineTo(vg, b.x, b.y);
  endPath();
}

void Painter::drawRect(Rect rect)
{
  beginPath();
  nvgRect(vg, rect.left, rect.top, rect.width(), rect.height());
  endPath();
}

void Painter::fillRect(Rect rect, Color c)
{
  nvgFillColor(vg, colorToNVGColor(c));
  beginPath();
  nvgRect(vg, rect.left, rect.top, rect.width(), rect.height());
  nvgFill(vg);
  setFillBrush(currState().fillBrush); // restore brush
}

// Image proxies (Painter::useImageProxies): a page thumbnail drew each page scan from its full size JPEG -
//  decoded, then copied into a fresh software painter - for a destination a tenth of its size.  The proxy is
//  a box filtered copy 2-4 times the destination's size, made once per image (by Image::contentId, so an
//  edited image gets a new one) and kept encoded, least recently used dropped past MAX_PROXY_BYTES.
struct ImageProxy { int factor; Image::EncodeBuff enc; unsigned int lastUse; };
static std::mutex proxyMutex;
static std::unordered_map<uint64_t, ImageProxy> imageProxies;
static size_t proxyBytes = 0;
static unsigned int proxyUseCount = 0;
static constexpr size_t MAX_PROXY_BYTES = 16 << 20;

// average each factor x factor block (alpha weighted); the last row and column may be partial blocks
static Image boxDownscale(const unsigned char* px, int w, int h, int factor, Image::Encoding encoding)
{
  int outw = (w + factor - 1)/factor, outh = (h + factor - 1)/factor;
  Image out(outw, outh, encoding);
  unsigned char* dst = out.bytes();
  std::vector<uint64_t> sums(size_t(outw)*4);
  std::vector<uint32_t> counts(outw);
  for(int oy = 0; oy < outh; ++oy) {
    std::fill(sums.begin(), sums.end(), 0);
    std::fill(counts.begin(), counts.end(), 0);
    int yend = std::min(h, (oy + 1)*factor);
    for(int y = oy*factor; y < yend; ++y) {
      const unsigned char* row = px + size_t(y)*w*4;
      for(int ox = 0; ox < outw; ++ox) {
        int xend = std::min(w, (ox + 1)*factor);
        uint64_t red = 0, green = 0, blue = 0, alphaSum = 0;
        for(int x = ox*factor; x < xend; ++x) {
          const unsigned char* pixel = row + 4*x;
          uint32_t alpha = pixel[3];
          red += pixel[0]*alpha;  green += pixel[1]*alpha;  blue += pixel[2]*alpha;  alphaSum += alpha;
        }
        uint64_t* sum = &sums[4*ox];
        sum[0] += red;  sum[1] += green;  sum[2] += blue;  sum[3] += alphaSum;
        counts[ox] += xend - ox*factor;
      }
    }
    unsigned char* outrow = dst + size_t(oy)*outw*4;
    for(int ox = 0; ox < outw; ++ox) {
      const uint64_t* sum = &sums[4*ox];
      unsigned char* pixel = outrow + 4*ox;
      if(sum[3] == 0) {
        pixel[0] = pixel[1] = pixel[2] = pixel[3] = 0;
        continue;
      }
      for(int channel = 0; channel < 3; ++channel)
        pixel[channel] = (unsigned char)((sum[channel] + sum[3]/2)/sum[3]);
      pixel[3] = (unsigned char)((sum[3] + counts[ox]/2)/counts[ox]);
    }
  }
  return out;
}

// draws image from its proxy if it is big and drawn much smaller; false to draw it as usual
static bool drawImageProxy(Painter* painter, const Rect& dest, const Image& image, Rect src, int flags)
{
  if(image.isNull() || int64_t(image.width)*image.height < (1 << 20))
    return false;
  if(!src.isValid())
    src = Rect::ltwh(0, 0, image.width, image.height);
  Transform2D tf = painter->getTransform();
  real devw = std::abs(dest.width())*std::sqrt(tf.m[0]*tf.m[0] + tf.m[1]*tf.m[1]);
  real devh = std::abs(dest.height())*std::sqrt(tf.m[2]*tf.m[2] + tf.m[3]*tf.m[3]);
  if(devw <= 0 || devh <= 0)
    return false;
  // image pixels per device pixel
  real ratio = std::min(src.width()/devw, src.height()/devh);
  if(ratio < 4)
    return false;
  int factor = int(ratio/2);
  Image::EncodeBuff enc;
  int proxyFactor = 0;
  {
    std::lock_guard<std::mutex> lock(proxyMutex);
    auto it = imageProxies.find(image.contentId);
    // a proxy with more detail than needed will do; one with less is made again
    if(it != imageProxies.end() && it->second.factor <= factor) {
      it->second.lastUse = ++proxyUseCount;
      enc = it->second.enc;
      proxyFactor = it->second.factor;
    }
  }
  if(!proxyFactor) {
    unsigned char* bytes = image.bytesOnce();
    if(!bytes)
      return false;
    Image small = boxDownscale(bytes, image.width, image.height, factor, image.encoding);
    bool jpeg = image.encoding == Image::JPEG && !image.hasTransparency();
    if(bytes != image.data) free(bytes);
    enc = jpeg ? small.encodeJPEG(90) : small.encodePNG();
    if(enc.empty())
      return false;
    proxyFactor = factor;
    std::lock_guard<std::mutex> lock(proxyMutex);
    ImageProxy& proxy = imageProxies[image.contentId];
    proxyBytes += enc.size();
    proxyBytes -= proxy.enc.size();
    proxy = ImageProxy{factor, enc, ++proxyUseCount};
    while(proxyBytes > MAX_PROXY_BYTES && imageProxies.size() > 1) {
      auto oldest = imageProxies.begin();
      for(auto entry = imageProxies.begin(); entry != imageProxies.end(); ++entry) {
        if(entry->second.lastUse < oldest->second.lastUse)
          oldest = entry;
      }
      proxyBytes -= oldest->second.enc.size();
      imageProxies.erase(oldest);
    }
  }
  // always drawn from the encoded proxy, so a thumbnail does not depend on whether the proxy was just made
  Image proxyImg = Image::decodeBuffer(enc.data(), enc.size());
  Rect proxySrc = Rect::ltrb(src.left/proxyFactor, src.top/proxyFactor, src.right/proxyFactor, src.bottom/proxyFactor);
  painter->useImageProxies = false;
  painter->drawImage(dest, proxyImg, proxySrc, flags);
  painter->useImageProxies = true;
  return true;
}

// frames a texture stays cached after it was last drawn, however full the cache is
static constexpr unsigned int KEEP_RECENT_FRAMES = 8;

void Painter::trimImageCache(int maxBytes)
{
  if(cachedBytes <= maxBytes)
    return;
  std::vector<std::pair<unsigned int, int>> byAge;  // (last frame drawn, handle)
  for(auto& entry : imgCache) {
    if(frameCount - entry.second.lastFrame > KEEP_RECENT_FRAMES)
      byAge.emplace_back(entry.second.lastFrame, entry.first);
  }
  std::sort(byAge.begin(), byAge.end());
  for(auto& item : byAge) {
    if(cachedBytes <= maxBytes)
      break;
    auto it = imgCache.find(item.second);
    cachedBytes -= it->second.bytes;
    imgCache.erase(it);
    nvgDeleteImage(vg, item.second);
  }
}

void Painter::drawImage(const Rect& dest, const Image& image, Rect src, int flags)
{
  if(useImageProxies && this != cachingPainter && drawImageProxy(this, dest, image, src, flags))
    return;
  // night mode: the map may want a rewritten copy of this image - unless it already declined this one
  const ColorMap* colorMap = currState().colorMap;
  int mapKey = colorMap ? colorMap->imageKey() : 0;
  if(mapKey && image.mappedKey == mapKey && image.mappedHandle == Image::UNMAPPED)
    mapKey = 0;
  int cachedHandle = !mapKey ? image.painterHandle : image.mappedKey == mapKey ? image.mappedHandle : -1;

  int handle;
  auto cached = this == cachingPainter && cachedHandle >= 0 ? imgCache.find(cachedHandle) : imgCache.end();
  if(cached != imgCache.end()) {
    handle = cachedHandle;
    cached->second.lastFrame = frameCount;
  }
  else {
    // a texture still being uploaded in parts (continueUploads): left out again while deferring, otherwise
    //  finished now - a drawing that is kept never misses the image
    int uploading = this == cachingPainter && cachedHandle >= 0 && pendingUploads.count(cachedHandle) ? cachedHandle
        : this == cachingPainter && mapKey && image.painterHandle >= 0 && pendingUploads.count(image.painterHandle)
        ? image.painterHandle : -1;
    if(uploading >= 0) {
      if(deferImageDecode) {
        ++deferredImages;
        return;
      }
      finishUpload(uploading);
    }
    // not decoded yet, and no plain texture to reuse: draw nothing now rather than decode on this frame
    if(deferImageDecode && this == cachingPainter && !image.data && int64_t(image.width)*image.height >= 512*512
        && !(image.painterHandle >= 0 && imgCache.count(image.painterHandle)) && !image.decodeReadyOrStart()) {
      ++deferredImages;
      return;
    }
  }
  cached = this == cachingPainter && cachedHandle >= 0 ? imgCache.find(cachedHandle) : imgCache.end();
  if(cached != imgCache.end()) {
    handle = cachedHandle;
    cached->second.lastFrame = frameCount;
  }
  else {
    //flags |= NVG_IMAGE_GENERATE_MIPMAPS; ... just seemed to make things more blurry
    flags |= sRGB() ? NVG_IMAGE_SRGB : 0;
    flags |= (this != cachingPainter) ? NVG_IMAGE_DISCARD : 0;
    auto bytes = image.bytesOnce();
    if(mapKey) {
      if(bytes == image.data) {
        bytes = (unsigned char*)malloc(image.dataLen());
        memcpy(bytes, image.data, image.dataLen());
      }
      if(!colorMap->mapImagePixels(bytes, image.width, image.height)) {
        // remembered even on a non-caching painter, so the decision is made once per image
        image.mappedKey = mapKey;
        image.mappedHandle = Image::UNMAPPED;
        mapKey = 0;
      }
    }
    // declined, and the plain texture is cached
    auto plain = !mapKey && this == cachingPainter && image.painterHandle >= 0 ?
        imgCache.find(image.painterHandle) : imgCache.end();
    bool reuse = plain != imgCache.end();
    if(reuse)
      plain->second.lastFrame = frameCount;
    // a big texture made from freshly decoded pixels, while deferring: created empty and filled a band of
    //  rows per frame (continueUploads), so no frame stalls on the whole upload - left out until complete
    const bool inParts = !reuse && deferImageDecode && uploadBytesPerFrame > 0 && this == cachingPainter
        && bytes != image.data && int64_t(image.width)*image.height >= 512*512;
    handle = reuse ? image.painterHandle
        : nvgCreateImageRGBA(vg, image.width, image.height, flags, inParts ? NULL : bytes);
    if(inParts && handle > 0) {
      pendingUploads[handle] = PendingUpload{bytes, image.width, image.height, 0, image.dataLen()};
      if(mapKey) {
        if(image.mappedHandle >= 0)
          invalidateImage(image.mappedHandle, image.dataLen());
        image.mappedHandle = handle;
        image.mappedKey = mapKey;
      }
      else
        image.painterHandle = handle;
      ++deferredImages;
      setFillBrush(currState().fillBrush);
      return;
    }
    if(bytes != image.data) free(bytes);
    if(this == cachingPainter && !reuse) {
      if(mapKey) {
        if(image.mappedHandle >= 0)
          invalidateImage(image.mappedHandle, image.dataLen());  // made for a different key
        image.mappedHandle = handle;
        image.mappedKey = mapKey;
      }
      else
        image.painterHandle = handle;
      imgCache[handle] = CachedImage{image.dataLen(), frameCount};
      cachedBytes += image.dataLen();
    }
  }

  if(!src.isValid())
    src = Rect::ltwh(0, 0, image.width, image.height);
  real sx = dest.width()/src.width(), sy = dest.height()/src.height();
  real ex = image.width*sx, ey = image.height*sy;
  real ox = dest.left - src.left*sx, oy = dest.top - src.top*sy;
  NVGpaint imgpaint = nvgImagePattern(vg, ox, oy, ex, ey, 0, handle, 1.0f);
  nvgBeginPath(vg);
  nvgRect(vg, dest.left, dest.top, dest.width(), dest.height());
  nvgFillPaint(vg, imgpaint);
  nvgFill(vg);
  // restore fill settings
  setFillBrush(currState().fillBrush);
}

void Painter::invalidateImage(int handle, int len)
{
  // an image never drawn by the caching painter (handle -1) must not touch its cache: it may be on a thread
  if(handle < 0 || !cachingPainter)
    return;
  auto pending = cachingPainter->pendingUploads.find(handle);
  if(pending != cachingPainter->pendingUploads.end()) {
    free(pending->second.bytes);
    cachingPainter->pendingUploads.erase(pending);
    nvgDeleteImage(cachingPainter->vg, handle);
    return;
  }
  auto it = cachingPainter->imgCache.find(handle);
  if(it != cachingPainter->imgCache.end()) {
    cachingPainter->cachedBytes -= it->second.bytes;
    cachingPainter->imgCache.erase(it);
    nvgDeleteImage(cachingPainter->vg, handle);
  }
}

// one band of rows of a part upload; true once the texture is complete (then it joins imgCache)
bool Painter::uploadRows(int handle, PendingUpload& upload, int maxBytes)
{
  const int rowBytes = upload.width*4;
  int rows = std::min(upload.height - upload.nextRow, std::max(1, maxBytes/rowBytes));
  // the backends take the whole image's pixels and pick the rows out (GL: UNPACK_SKIP_ROWS)
  NVGparams* params = nvgInternalParams(vg);
  params->renderUpdateTexture(params->userPtr, handle, 0, upload.nextRow, upload.width, rows, upload.bytes);
  upload.nextRow += rows;
  if(upload.nextRow < upload.height)
    return false;
  free(upload.bytes);
  imgCache[handle] = CachedImage{upload.len, frameCount};
  cachedBytes += upload.len;
  return true;
}

void Painter::finishUpload(int handle)
{
  auto it = pendingUploads.find(handle);
  if(it == pendingUploads.end())
    return;
  uploadRows(handle, it->second, INT_MAX);
  pendingUploads.erase(it);
}

int Painter::continueUploads()
{
  int completed = 0;
  int budget = uploadBytesPerFrame;
  for(auto it = pendingUploads.begin(); it != pendingUploads.end() && budget > 0;) {
    PendingUpload& upload = it->second;
    int before = upload.nextRow;
    bool done = uploadRows(it->first, upload, budget);
    budget -= (upload.nextRow - before)*upload.width*4;
    if(!done)
      break;
    it = pendingUploads.erase(it);
    ++completed;
  }
  return completed;
}

bool Painter::isImageCached(const Image& image)
{
  Painter* cache = cachingPainter;
  if(!cache)
    return false;
  // imgCache is keyed by texture handle (LRU eviction, so handles are not a contiguous range)
  //  - a texture still being uploaded in parts counts: its pixels are no longer in the Image
  auto has = [cache](int handle) {
    return handle >= 0 && (cache->imgCache.count(handle) || cache->pendingUploads.count(handle));
  };
  return has(image.painterHandle) || has(image.mappedHandle);
}

void Painter::setAtlasTextThreshold(float thresh)
{
  atlasTextThresh = thresh;
  nvgAtlasTextThreshold(vg, thresh);
}

// returns new x position
real Painter::drawText(real x, real y, const char* start, const char* end)
{
  auto lock = getFonsLock(this);
  bool faux = currState().fauxItalic || currState().fauxBold;
  if(currState().strokeBrush.isNone() && !faux)
    return nvgText(vg, x, y, start, end);
  float weight = (currState().fontWeight - 400)/300.0;
#ifdef FONS_SDF
  // support for drawing faux bold and text w/ halo using SDF
  if(currState().fontPixelSize*getTransform().avgScale() < atlasTextThresh && !currState().fauxItalic) {
    real adv = 0;
    float strokeadj = 0;  // default 0 for StrokeOuter
    if(!currState().strokeBrush.isNone()) {
      if(currState().strokeAlign == StrokeCenter) strokeadj = currState().strokeWidth/2;
      else if(currState().strokeAlign == StrokeInner) strokeadj = currState().strokeWidth;
      nvgFontBlur(vg, currState().strokeWidth + weight - strokeadj);
      // nvgText uses fill
      nvgFillColor(vg, colorToNVGColor(currState().strokeBrush.color()));
      adv = nvgText(vg, x, y, start, end);
      setFillBrush(currState().fillBrush);  // restore
    }
    if(!currState().fillBrush.isNone()) {
      nvgFontBlur(vg, weight - strokeadj);
      adv = nvgText(vg, x, y, start, end);
    }
    nvgFontBlur(vg, 0);
    return adv;
  }
#endif
  // have to render as paths
  if(faux) save();  //nvgSave(vg);
  if(currState().fauxBold && currState().strokeBrush.isNone())
    setStroke(currState().fillBrush, currState().fontPixelSize*0.05*weight, FlatCap, MiterJoin);
  if(currState().fauxItalic) {
    // y translation must be applied before skew
    nvgTranslate(vg, -0.1*currState().fontPixelSize, y);
    nvgSkewX(vg, -13*M_PI/180);
    y = 0;
  }
  real nextx = nvgTextAsPaths(vg, x, y, start, end);
  if(!currState().strokeBrush.isNone() && currState().strokeAlign == StrokeOuter) {
    nvgStroke(vg);
    if(!currState().fillBrush.isNone())
      nvgFill(vg);
  }
  else
    endPath();
  if(faux) restore();  //nvgRestore(vg);
  return nextx;
}

// Note that text measurement depends on current painter state and thus cannot be static methods
// return X advance; if passed, boundsout is united with the text bounding rect (if boundsout is an
//  invalid rect, this will just set it equal to the text rect)
// TODO: adjust text bounds for faux italic/bold!
real Painter::textBounds(real x, real y, const char* s, const char* end, Rect* boundsout)
{
  auto lock = getFonsLock(this);
  float bounds[4];
  real advX = nvgTextBounds(vg, x, y, s, end, &bounds[0]);
  if(boundsout)
    boundsout->rectUnion(getTransform().mapRect(Rect::ltrb(bounds[0], bounds[1], bounds[2], bounds[3])));
  return advX;
}

int Painter::textGlyphPositions(real x, real y, const char* start, const char* end, std::vector<GlyphPosition>* pos_out)
{
  auto lock = getFonsLock(this);
  size_t len = end ? end - start : strlen(start);
  std::vector<NVGglyphPosition> positions(len);
  int npos = nvgTextGlyphPositions(vg, x, y, start, end, positions.data(), len);
  for(int ii = 0; ii < npos; ++ii) {
    auto& p = positions[ii];
    pos_out->push_back({size_t(p.str - start), p.x, p.minx, p.maxx});  //Rect::ltrb(positions[ii].minx, y, positions[ii].maxx, y));
  }
  return npos;
}

std::string Painter::textBreakLines(const char* start, const char* end, float width, int maxLines)
{
  std::vector<FONStextRow> rows(maxLines);
  int nlines = nvgTextBreakLines(vg, start, end, width, rows.data(), maxLines);
  if(nlines <= 0) return "";
  std::string res(rows[0].start, rows[0].end - rows[0].start);
  for(int ii = 1; ii < nlines; ++ii) {
    res.append("\n").append(rows[ii].start, rows[ii].end - rows[ii].start);
  }
  return res;
}

real Painter::textLineHeight()
{
  auto lock = getFonsLock(this);
  float lineh = 0;
  nvgTextMetrics(vg, NULL, NULL, &lineh);
  return lineh;
}

void Painter::setTextAlign(TextAlign align)
{
  nvgTextAlign(vg, align);
}

bool Painter::setAntiAlias(bool antialias)
{
  // nanovg state includes antialias, but it can't be read back, so just keep track of it in painterStates
  bool prev = currState().antiAlias;
  currState().antiAlias = antialias;
  nvgShapeAntiAlias(vg, antialias);
  return prev;
}

// Colors reach the backends premultiplied, so multiply is S*D + D*(1 - Sa) and screen is S + D*(1 - S).
//  Both keep source-over's alpha.  The GL blend for multiply is exact only over an opaque destination (the
//  full formula has an extra S*(1 - Da) term no blend factor can express) - fine for the screen, which
//  always has the page under it; the software renderer and the GL framebuffer-fetch shader do the full
//  formula, so multiply onto a transparent image still shows the source.
void Painter::setCompOp(CompOp op)
{
  currState().compOp = op;
  // multiply can only darken, so on a dark backdrop it hides what it paints; screen is its mirror image
  //  (multiply with every color inverted), which lightens a dark backdrop by as much as multiply darkens
  //  a light one, and leaves light content (e.g. light text on a dark page) as light as it was
  if(op == CompOp_Multiply && currState().darkBackdrop)
    op = CompOp_Screen;
  if(op == CompOp_Clear)
    nvgGlobalCompositeBlendFunc(vg, NVG_ZERO, NVG_ZERO);
  else if(op == CompOp_Multiply)
    nvgGlobalCompositeBlendFuncSeparate(vg, NVG_DST_COLOR, NVG_ONE_MINUS_SRC_ALPHA, NVG_ONE, NVG_ONE_MINUS_SRC_ALPHA);
  else if(op == CompOp_Screen)
    nvgGlobalCompositeBlendFuncSeparate(vg, NVG_ONE, NVG_ONE_MINUS_SRC_COLOR, NVG_ONE, NVG_ONE_MINUS_SRC_ALPHA);
  else if(op < NOT_SUPPORTED)
    nvgGlobalCompositeOperation(vg, op);
}

void Painter::setOpacity(real opacity)
{
  float a = opacity;
  currState().globalAlpha = a;
  // this is an ugly hack, and assumes transparent color is dark
  if(a < 1.0f && a > 0.0f && sRGB() && currState().sRGBAdjAlpha)
    a = 1.0f - pow(1.0f - a, 2.2f);
  nvgGlobalAlpha(vg, a);
}

// fill/stroke paint, font

static ColorF sRGBtoLinear(Color c)
{
  ColorF res;
  res.r = nvgSRGBtoLinear(c.red());
  res.g = nvgSRGBtoLinear(c.green());
  res.b = nvgSRGBtoLinear(c.blue());
  res.a = c.alphaF();
  return res;
}

static Color linearTosRGB(ColorF c)
{
  static float ig = 1/2.31f;
  return Color::fromFloat(powf(c.r, ig), powf(c.g, ig), powf(c.b, ig), c.a);
}

static ColorF colorInterpF(ColorF a, ColorF b, float u)
{
  ColorF res;
  res.r = (1-u)*a.r + u*b.r;
  res.g = (1-u)*a.g + u*b.g;
  res.b = (1-u)*a.b + u*b.b;
  res.a = (1-u)*a.a + u*b.a;
  return res;
}

NVGpaint Painter::getGradientPaint(const Gradient* grad)
{
  if(grad->stops().empty())
    return nvgLinearGradient(vg, 0, 0, 1, 0, {0}, {0});

  NVGpaint paint;
  // we could add a flag for SW renderer to support sRGB interp directly, but match GL renderer for now
  bool xinterp = (sRGB() ? Gradient::LinearColorInterp : Gradient::sRGBColorInterp) != grad->colorInterp;
  bool alphaonly = grad->stops().front().second.opaque() == grad->stops().back().second.opaque();
  bool multi = grad->stops().size() > 2 || (grad->stops().size() > 1 && xinterp && !alphaonly);
  // nanovg gradients basically assume param scale roughly matches actual size of object, in particular
  //  clamping feather to be >= 1.0 and using 1e5 offset for linear grad
  real scale = std::max(1000.0, std::max(deviceRect.width(), deviceRect.height()));
  GradientStop stop1 = multi ? GradientStop(0, Color::BLACK) : grad->stops().front();
  GradientStop stop2 = multi ? GradientStop(1, Color::WHITE) : grad->stops().back();
  NVGcolor cin = colorToNVGColor(stop1.second);
  NVGcolor cout = colorToNVGColor(stop2.second);
  if(grad->type == Gradient::Linear) {
    const Gradient::LinearGradCoords& g = grad->coords.linear;
    // we need s1 != s2 in order to specify direction of gradient
    real s1 = stop1.first;
    real s2 = stop2.first == s1 ? s1 + 0.1/scale : stop2.first;
    real x1 = scale * ( g.x1 + s1*(g.x2 - g.x1) );
    real y1 = scale * ( g.y1 + s1*(g.y2 - g.y1) );
    real x2 = scale * ( g.x1 + s2*(g.x2 - g.x1) );
    real y2 = scale * ( g.y1 + s2*(g.y2 - g.y1) );
    paint = nvgLinearGradient(vg, x1, y1, x2, y2, cin, cout);
  }
  else if(grad->type == Gradient::Radial) {
    const Gradient::RadialGradCoords& g = grad->coords.radial;
    // nanovg doesn't support offset radial gradients (fx != cx or fy != cy)
    real rin = scale * stop1.first*g.radius;  //Point(g.fx - g.cx, g.fy - g.cy).dist();
    real rout = scale * stop2.first*g.radius;
    paint = nvgRadialGradient(vg, scale * g.cx, scale * g.cy, rin, rout, cin, cout);
  }
  else if(grad->type == Gradient::Box) {
    const Gradient::BoxGradCoords& g = grad->coords.box;
    paint = nvgBoxGradient(vg, g.x, g.y, g.w, g.h, g.r, g.feather, cin, cout);
  }

  if(multi) {
    // the texture bakes in stop colors, so with a color map (night mode) it is built per draw, not cached -
    //  a cached one would keep whichever mode it was first drawn in
    const ColorMap* colorMap = currState().colorMap;
    bool caching = this == cachingPainter && !colorMap;
    int handle = caching ? grad->painterHandle.handle : -1;
    if(handle <= 0) {  //imgHandleBase
      auto& stops = grad->stops();
      auto stopColor = [colorMap](Color c){ return colorMap ? colorMap->map(c) : c; };
      // in general, we can't premultiply in sRGB space, so we don't use premultiplied texture
      int flags = (!caching ? NVG_IMAGE_DISCARD : 0) | (sRGB() ? NVG_IMAGE_SRGB : 0);
      if(grad->colorInterp == Gradient::LinearColorInterp) {
        size_t w = 256;
        std::vector<color_t> img(w);
        real f = 0, fstep = 1.0/(w - 1);
        ColorF c0 = sRGBtoLinear(stopColor(stops[0].second));
        ColorF c1 = sRGBtoLinear(stopColor(stops[1].second));
        for (size_t pidx = 0, sidx = 0; pidx < w; ++pidx) {
          while (f > stops[sidx+1].first && sidx < stops.size() - 2) {
            ++sidx;
            c0 = sRGBtoLinear(stopColor(stops[sidx].second));
            c1 = sRGBtoLinear(stopColor(stops[sidx+1].second));
          }
          ColorF c = colorInterpF(c0, c1, (f - stops[sidx].first)/(stops[sidx+1].first - stops[sidx].first));
          img[pidx] = linearTosRGB(c).color;  // this is why we can't use nvgMultiGradient for this case
          f += fstep;
        }
        handle = nvgCreateImageRGBA(vg, int(w), 1, flags, (unsigned char*)img.data());
      }
      else {
        std::vector<float> fstops;
        std::vector<NVGcolor> colors;
        fstops.reserve(stops.size());
        colors.reserve(stops.size());
        for(auto& stop : stops) {
          fstops.push_back(float(stop.first));
          colors.push_back(colorToNVGColor(stop.second));
        }
        handle = nvgMultiGradient(vg, flags, fstops.data(), colors.data(), fstops.size());
      }
      if(caching)
        grad->painterHandle.handle = handle;
    }
    paint.image = handle;
  }

  float xform[6];
  if(grad->type != Gradient::Box) {
    nvgTransformScale(xform, 1/scale, 1/scale);
    nvgTransformMultiply(paint.xform, xform);
  }
  if(grad->coordinateMode() == Gradient::ObjectBoundingMode && grad->objectBBox.isValid()) {
    nvgTransformScale(xform, grad->objectBBox.width(), grad->objectBBox.height());
    nvgTransformMultiply(paint.xform, xform);
    nvgTransformTranslate(xform, grad->objectBBox.left, grad->objectBBox.top);
    nvgTransformMultiply(paint.xform, xform);
  }
  return paint;
}

void Painter::setFillBrush(const Brush& b)
{
  currState().fillBrush = b;
  if(b.gradient())
    nvgFillPaint(vg, getGradientPaint(b.gradient()));
  else
    nvgFillColor(vg, colorToNVGColor(b.color()));
}

void Painter::setStrokeBrush(const Brush& b)
{
  currState().strokeBrush = b;
  if(b.gradient())
    nvgStrokePaint(vg, getGradientPaint(b.gradient()));
  else
    nvgStrokeColor(vg, colorToNVGColor(b.color()));
}

void Painter::setStrokeCap(CapStyle cap) { currState().strokeCap = cap;  nvgLineCap(vg, cap); }
void Painter::setStrokeJoin(JoinStyle join) { currState().strokeJoin = join;  nvgLineJoin(vg, join); }
void Painter::setMiterLimit(real lim) { currState().strokeMiterLimit = lim;  nvgMiterLimit(vg, lim); }
void Painter::setStrokeWidth(real w) { currState().strokeWidth = w;  nvgStrokeWidth(vg, w); }
void Painter::setDashArray(float* dashes) { currState().strokeDashes = dashes;  nvgDashArray(vg, dashes); }
void Painter::setDashOffset(real offset) { currState().strokeDashOffset = offset;  nvgDashOffset(vg, offset); }

void Painter::setStroke(const Brush& b, real w, CapStyle cap, JoinStyle join)
{
  setStrokeBrush(b);
  setStrokeWidth(w);
  setStrokeCap(cap);
  setStrokeJoin(join);
}

void Painter::resolveFont()
{
  auto lock = getFonsLock(this);
  bool italic = currState().fontStyle != StyleNormal;
  bool bold  = currState().fontWeight > 550;
  int res = -1;
  if(bold && italic) {
    res = nvgFontFaceId(vg, currState().boldItalicFontId);
    bold = italic = res < 0;  // still need bold and italic?
  }
  if(res < 0 && bold) {
    res = nvgFontFaceId(vg, currState().boldFontId);
    bold = res < 0;  // still need (faux) bold?
  }
  if(res < 0 && italic) {
    res = nvgFontFaceId(vg, currState().italicFontId);
    italic = res < 0;  // still need (faux) italic?
  }
  if(res < 0)
    nvgFontFaceId(vg, currState().fontId);
  currState().fauxBold = bold;
  currState().fauxItalic = italic;
}

// nanovg won't render or calc bounds if unknown font is set; don't set and return false if font not found
bool Painter::setFontFamily(const char* family)
{
  int fontid = nvgFindFont(vg, family);
  if(fontid == -1)
    return false;
  if(fontid == currState().fontId)
    return true;
  std::string fam(family);
  currState().fontId = fontid;
  currState().boldFontId = nvgFindFont(vg, (fam + "-bold").c_str());
  currState().italicFontId = nvgFindFont(vg, (fam + "-italic").c_str());
  currState().boldItalicFontId = nvgFindFont(vg, (fam + "-bold-italic").c_str());
  resolveFont();
  return true;
}

void Painter::setFontWeight(int weight)
  { if(currState().fontWeight != weight) { currState().fontWeight = weight; resolveFont(); } }

void Painter::setFontStyle(FontStyle style)
  { if(currState().fontStyle != style) { currState().fontStyle = style; resolveFont(); } }

void Painter::setFontSize(real px) { currState().fontPixelSize = px;  nvgFontSize(vg, px);}  //pt * 2.08

void Painter::setLetterSpacing(real px) { currState().letterSpacing = px;  nvgTextLetterSpacing(vg, px);}

// sRGB: see nanovg-2 readme for more, but in short, images and colors (i.e. #XXXXXX) are always in sRGB
//  space, but blending should happen in linear space, i.e. shaders should work in linear space, so inputs to
//  shaders should be converted to linear (automatic w/ sRGB texture for images, manual for colors as below)
//  and outputs converted back to sRGB (by writing to sRGB framebuffer and enabling GL_FRAMEBUFFER_SRGB)

// nanovg now handles sRGB conversion based on NVG_SRGB flag passed to nvgCreate
NVGcolor Painter::colorToNVGColor(Color color, float alpha)
{
  float a = alpha >= 0 ? alpha : color.alpha() / 255.0f;
  if(a < 1.0f && a > 0.0f && sRGB() && currState().sRGBAdjAlpha)
    a = 1.0f - std::pow(1.0f - a, 2.2f);
  if(currState().colorMap)
    color = currState().colorMap->map(color);
  return nvgRGBA(color.red(), color.green(), color.blue(), (unsigned char)(a*255.0f + 0.5f));
}

// Gradient

UniqueHandle::UniqueHandle(const UniqueHandle& other) : handle(-1)
{
#if IS_DEBUG
  if(other.handle >= 0)
    PLATFORM_LOG("UniqueHandle copied!");
#endif
}

void Gradient::invalidate() const
{
  //Painter::invalidateImage(painterHandle.handle, 0);  // gradients not counted toward cachedBytes
  if(painterHandle.handle > 0 && Painter::cachingPainter) {
    nvgDeleteImage(Painter::cachingPainter->vg, painterHandle.handle);
    painterHandle.handle = -1;
  }
}

// Color
// HSV ref: Foley, van Dam, et. al. (1st ed. in C) 13.3

ColorF ColorF::fromHSV(float h, float s, float v, float a)
{
  h = h >= 360 ? 0 : h;
  int h6floor = std::floor(h/60);
  float h6frac = h/60 - h6floor;
  float p = v * (1 - s);
  float q = v * (1 - s*h6frac);
  float t = v * (1 - (s * (1 - h6frac)));
  float r = 0, g = 0, b = 0;
  switch(h6floor) {
    case 0: r = v; g = t; b = p; break;
    case 1: r = q; g = v; b = p; break;
    case 2: r = p; g = v; b = t; break;
    case 3: r = p; g = q; b = v; break;
    case 4: r = t; g = p; b = v; break;
    case 5: r = v; g = p; b = q; break;
  }
  return {r, g, b, a};
}

float ColorF::hueHSV() const
{
  //int r = red(), g = green(), b = blue();
  float max = valueHSV();
  float min = std::min(std::min(r, g), b);
  float delta = max - min;
  float hue = 0;
  if(max == 0 || delta == 0)  // i.e., if sat == 0
    hue = 0;
  else if(max == r)
    hue = (60*(g - b))/delta;
  else if(max == g)
    hue = 120 + (60*(b - r))/delta;
  else if(max == b)
    hue = 240 + (60*(r - g))/delta;
  if(hue < 0)
    hue += 360;
  return hue;
}

float ColorF::satHSV() const
{
  float max = valueHSV();
  float min = std::min(std::min(r, g), b);
  return max > 0 ? (max - min)/max : 0;
}

float ColorF::valueHSV() const
{
  return std::max(std::max(r, g), b);
}
