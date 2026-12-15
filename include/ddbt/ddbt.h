/* ddb-tilers C API.
 *
 * Shaped after DroneDB's libddb exports (DDBMemoryTileFmt, DDBVSIFree, DDBBuild) so that the
 * bench driver can load either backend through dlopen() and so that the later libddb
 * integration is a thin shim.
 *
 * Error handling: every function returns a ddbtErr. The message of the last failed call on the
 * calling thread is available through ddbtLastError() (never NULL, "" when the last call
 * succeeded). Outputs are written only on DDBT_ERR_NONE; on any other code an output pointer
 * is left untouched.
 *
 * SPDX-License-Identifier: MPL-2.0 */
#ifndef DDBT_H
#define DDBT_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32)
#if defined(DDBT_BUILDING_SHARED)
#define DDBT_API __declspec(dllexport)
#elif defined(DDBT_SHARED)
#define DDBT_API __declspec(dllimport)
#else
#define DDBT_API
#endif
#elif defined(__GNUC__) || defined(__clang__)
#define DDBT_API __attribute__((visibility("default")))
#else
#define DDBT_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** Error codes. The values 0..9 that exist in libddb's DDBErr have the same value here, so a
 * caller can treat the two enums alike; codes from 100 are specific to ddbt. */
typedef enum ddbtErr
{
    DDBT_ERR_NONE = 0,             /* no error */
    DDBT_ERR_EXCEPTION = 1,        /* generic failure (message in ddbtLastError) */
    DDBT_ERR_CANCELED = 4,         /* canceled by the caller */
    DDBT_ERR_NOTFOUND = 6,         /* the input does not exist */
    DDBT_ERR_INVALIDARGS = 7,      /* an argument is invalid: fix the call, do not retry */
    DDBT_ERR_REFUSED = 8,          /* a valid argument the input cannot honour (a formula that does not
                                      exist or that the raster cannot compute): the same call never
                                      succeeds (libddb's RefusedArgumentException) */
    DDBT_ERR_NO_SPACE = 9,         /* the device is full: the same call may succeed once there is room */
    DDBT_ERR_NOT_IMPLEMENTED = 100, /* the feature is not implemented (yet) */
    DDBT_ERR_TOO_LARGE = 101        /* the result would be larger than the limit the caller gave: the same call
                                       never succeeds (ddbtClipCopc maxBytes) */
} ddbtErr;

/** Library version, "major.minor.patch": never NULL, static storage. */
DDBT_API const char *ddbtVersion(void);

/** Message of the last failed call on this thread: never NULL, "" when the last call
 * succeeded. Owned by the library, valid until the next ddbt call on the same thread. The
 * accessors ddbtVersion, ddbtLastError and ddbtFree do not touch it. */
DDBT_API const char *ddbtLastError(void);

/** Generate a tile in memory. Same arguments and semantics as DroneDB 2.4.1's DDBMemoryTileFmt.
 * PNG tiles are written at zlib level 1, WebP tiles lossy at quality 80, JPEG at quality 75;
 * tiles without transparent pixels have no alpha band.
 * Inputs: a GeoTIFF / COG is tiled in place (directly when it is in EPSG:3857, else on the grid of
 * the EPSG:3857 COG DroneDB would build for it); a COPC point cloud (a name ending in ".copc.laz")
 * is tiled by the point-cloud tiler. Other rasters need a conversion to a COG first, which ddbt
 * does not do yet: DDBT_ERR_NOT_IMPLEMENTED (so do remote URLs, but a COPC at an http(s) URL with
 * a remote reader: ddbtSetRemoteReader).
 * Codes: DDBT_ERR_INVALIDARGS for a bad argument (no path, NULL outputs, negative coordinates or
 * tile size, a tile size that is not a power of two, an unknown format), DDBT_ERR_NOTFOUND when
 * the input does not exist, DDBT_ERR_REFUSED for a COPC whose root node holds more points than
 * the tile budget (copcTileMaxPoints of ddbtConfigure), DDBT_ERR_EXCEPTION otherwise (libddb 2.4.1's DDBMemoryTileFmt, a 1.x
 * export, folds the first two into DDBERR_EXCEPTION; the messages are the same).
 * @param inputPath path of the input raster (GeoTIFF / COG)
 * @param tz,tx,ty tile coordinates; ty is an XYZ row (north = 0) when tms is true, a TMS row
 *        (south = 0) when tms is false: libddb 2.4.1's inverted flag, kept
 * @param outBuffer receives the encoded tile; release it with ddbtFree
 * @param outBufferSize receives the size in bytes of *outBuffer
 * @param tileSize tile size in pixels (a power of two: 256 or 512 on the web)
 * @param tms see ty
 * @param forceRecreate bypass the encoded-tile cache
 * @param inputPathHash optional hash of the resource (may be NULL; unused for local files)
 * @param outputFormat "png", "jpeg"/"jpg" or "webp" (or their MIME types), NULL or "" for PNG
 * @return DDBT_ERR_NONE on success, an error otherwise */
DDBT_API ddbtErr ddbtMemoryTileFmt(const char *inputPath, int tz, int tx, int ty, uint8_t **outBuffer,
                                   int *outBufferSize, int tileSize, bool tms, bool forceRecreate,
                                   const char *inputPathHash, const char *outputFormat);

/** Options of ddbtMemoryTileEx2: the same layout and rules as libddb's DDBRasterOptions. Set
 * structSize to sizeof(ddbtRasterOptions) (at least offsetof(ddbtRasterOptions, formula)) and
 * every other field explicitly; bytes beyond the known struct must be zero. */
typedef struct ddbtRasterOptions
{
    uint32_t structSize; /* sizeof(ddbtRasterOptions) */
    uint32_t flags;      /* DDBT_RASTER_OPT_* bits */
    double nodata;       /* with DDBT_RASTER_OPT_NODATA: a finite NoData value replacing every band's */
    double bbox[4];      /* with DDBT_RASTER_OPT_BBOX: checked (finite), not used by tiles */
    const char *formula; /* not used by tiles (the formula is an argument) */
    const char *rescaleUnit; /* with a thermal formula: the unit of rescale ("K", "C", "F", ...) */
} ddbtRasterOptions;

#define DDBT_RASTER_OPT_NODATA 0x1u
#define DDBT_RASTER_OPT_BBOX 0x2u

/** A tile with visualisation parameters: the arguments and semantics of DroneDB 2.4.1's
 * DDBMemoryTileEx2 (always PNG). A tile out of the raster's bounds fails "Out of bounds" unless
 * no parameter is set (then it is the plain, transparent tile). A colormap without a formula
 * paints a raster of one data band, or one band chosen by bands / preset, over the rescale or
 * the band's exact minimum to maximum. A formula is painted with its colormap (rdylgn by
 * default) over the rescale, its own range, else the 2nd to 98th percentile of the tile.
 * Codes: DDBT_ERR_INVALIDARGS for bad arguments, DDBT_ERR_REFUSED for a formula that does not
 * exist or that the raster cannot compute ("Unknown formula: X", "Requires bands: RN"), DDBT_ERR_NOTFOUND,
 * DDBT_ERR_NOT_IMPLEMENTED (as ddbtMemoryTileFmt), DDBT_ERR_EXCEPTION otherwise.
 * @param preset, bands, formula, bandFilter, colormap, rescale as DDBMemoryTileEx2 (each may be NULL)
 * @param options NULL, or the NoData override (and the unit of a thermal rescale)
 * @param outBuffer, outBufferSize the PNG; release it with ddbtFree */
DDBT_API ddbtErr ddbtMemoryTileEx2(const char *inputPath, int tz, int tx, int ty, int tileSize, bool tms,
                                   bool forceRecreate, const char *inputPathHash, const char *preset,
                                   const char *bands, const char *formula, const char *bandFilter,
                                   const char *colormap, const char *rescale, const ddbtRasterOptions *options,
                                   uint8_t **outBuffer, int *outBufferSize);

/** ddbtMemoryTileEx2 in a chosen format: the arguments and semantics of libddb 2.5's DDBMemoryTileEx3. The
 * visualisation tile is encoded once in outputFormat ("png", "jpeg"/"jpg" or "webp", or their MIME types;
 * NULL or "" for PNG, the bytes of ddbtMemoryTileEx2), so a host that serves WebP does not decode a PNG to
 * encode it again. An unsupported format is DDBT_ERR_INVALIDARGS, checked after the options. */
DDBT_API ddbtErr ddbtMemoryTileEx3(const char *inputPath, int tz, int tx, int ty, int tileSize, bool tms,
                                   bool forceRecreate, const char *inputPathHash, const char *preset,
                                   const char *bands, const char *formula, const char *bandFilter,
                                   const char *colormap, const char *rescale, const ddbtRasterOptions *options,
                                   const char *outputFormat, uint8_t **outBuffer, int *outBufferSize);

/** A thumbnail of a COPC point cloud: the whole cloud fitted, centred, in a square of size x size
 * pixels, as RGBA (8 bits a channel, straight alpha, transparent background; size * size * 4
 * bytes), drawn as the modern tiles are (a disc on each point with a per-pixel depth test; points
 * in their colours, a cloud without colours in the ramp over its height range). In EPSG:3857, north
 * up, when the cloud has a footprint, else in its own x, y (no CRS, or none that transforms to
 * EPSG:3857). It reads the deepest octree levels whose points, with those of every shallower level,
 * fit pointBudget (0: 2 per pixel), at least the root; a root of more points than the tile budget
 * (copcTileMaxPoints of ddbtConfigure) is DDBT_ERR_REFUSED, not read. A COPC at an http(s) URL is read through the
 * remote reader (ddbtSetRemoteReader).
 * Codes: DDBT_ERR_INVALIDARGS for a bad argument (no path, NULL outputs, a size outside 1..16384)
 * or a file that is not a COPC, DDBT_ERR_NOTFOUND, DDBT_ERR_NOT_IMPLEMENTED (a remote path without
 * a reader), DDBT_ERR_EXCEPTION otherwise (a cloud of zero extent or without points).
 * @param outRgba receives the pixels; release them with ddbtFree
 * @param outRgbaSize receives size * size * 4 */
DDBT_API ddbtErr ddbtRenderCopcThumbnail(const char *inputPath, int size, uint64_t pointBudget, uint8_t **outRgba,
                                         int *outRgbaSize);

/** An 8-bit, pixel-interleaved image for ddbtEncodeImage. channels: 1 grey (or palette
 * indices when palette is set), 2 grey + alpha, 3 RGB, 4 RGBA. stride: bytes from one row to the
 * next, 0 for width * channels. palette: paletteSize (1 to 256) RGBA quadruples of a 1-channel
 * image, NULL for grey. The pixels and the palette are not kept after the call. */
typedef struct ddbtImage
{
    const uint8_t *pixels;
    uint32_t width;
    uint32_t height;
    uint32_t channels;
    size_t stride;
    const uint8_t *palette;
    uint32_t paletteSize;
} ddbtImage;

/** Encodes an image as PNG, JPEG or WebP with the rules of the tiles: PNG at zlib level 1, JPEG
 * quality 75 and WebP quality 80 by default; an alpha channel that is 255 everywhere is not
 * written; JPEG has no alpha (pixels of alpha 0 are written white, grey stays grey); WebP is
 * always RGB or RGBA; a fully transparent image gives the same bytes as a blank tile of its size.
 * Codes: DDBT_ERR_INVALIDARGS for a bad argument (NULL image or outputs, an image of no pixels,
 * channels outside 1..4, a stride shorter than a row, a palette on more than one channel, a
 * quality outside 0..100, an unknown format), DDBT_ERR_EXCEPTION otherwise.
 * @param format "png", "jpeg"/"jpg" or "webp" (or their MIME types), NULL or "" for PNG
 * @param quality JPEG / WebP quality 1 to 100, 0 for the default of the format; ignored for PNG
 * @param outBuffer receives the encoded image; release it with ddbtFree
 * @param outBufferSize receives the size in bytes of *outBuffer */
DDBT_API ddbtErr ddbtEncodeImage(const ddbtImage *image, const char *format, int quality, uint8_t **outBuffer,
                                 int *outBufferSize);

/** Release a buffer or string returned by ddbt (counterpart of DDBVSIFree and DDBFree).
 * NULL is a no-op. */
DDBT_API ddbtErr ddbtFree(void *ptr);

/** Progress of a build: the fraction done (0..1, never decreasing) and the phase name.
 * Called while the build runs, possibly from another thread than the caller's, never
 * concurrently with itself. It must return quickly and must not call back into ddbt. */
typedef void (*ddbtProgressCallback)(double fraction, const char *phase, void *userData);

/** Build a Cloud Optimized GeoTIFF.
 * The input is a GeoTIFF, a JPEG 2000 file, or a photo (JPEG, PNG, GIF, WebP, TIFF or DNG without
 * georeferencing) georeferenced by the "gcps" option: [[pixel, line, x, y], ...] in "gcpSrs"
 * ("EPSG:4326" by default); "targetSrs": "source" then writes the photo in that CRS (gdalwarp's
 * grid, nearest neighbour) instead of the EPSG:3857 COG, "outScale" resamples the photo first.
 * "sourceStatistics": "<path>" writes there the exact statistics of the pixels of the input (not of
 * the COG: before the warp, the resampling and the encoding), counted in the build pass as it reads
 * them (no other read of the input), in the schema of the sidecar "<output>.stats.json" (version
 * DDBT_STATISTICS_VERSION, "exact": true, "bands": {"<b>": {min, max, mean, std, valid, total}}; a band
 * without a pixel with a value left out). Their rules are those of ddbtRasterStatistics on the input: a
 * pixel has no value when it is not finite, at the NoData value, or not fully opaque (its alpha not the
 * opaque value of the alpha band, ddbtAlphaOpaqueValue; without an alpha band its per-dataset mask not
 * 255); a complex band is measured by its magnitude; the values are raw (no scale or offset); the alpha
 * band has statistics too. For a
 * photo they are those of the file, before "outScale". Without the option nothing is counted.
 * The other options are listed in src/api/build_api.cpp.
 * @param inputPath source raster
 * @param outputPath destination file
 * @param optionsJson JSON object with options, or NULL / "" for the defaults
 * @return DDBT_ERR_NONE on success, an error otherwise (DDBT_ERR_NOT_IMPLEMENTED for an input
 *         ddbt does not handle) */
DDBT_API ddbtErr ddbtBuildCog(const char *inputPath, const char *outputPath, const char *optionsJson);

/** ddbtBuildCog with progress: phases "warping", "overviews", "compressing", "statistics"
 * (DroneDB's names; they follow the fraction, the single pass does them together).
 * @param progress NULL for none
 * @param userData passed to progress */
DDBT_API ddbtErr ddbtBuildCog2(const char *inputPath, const char *outputPath, const char *optionsJson,
                               ddbtProgressCallback progress, void *userData);

/** Whether a raster is already an optimized COG, which a COG build encodes again on its own grid
 * without a warp: in EPSG:3857, tiled in square blocks of 256 or 512 pixels, with overviews. A
 * raster georeferenced by ground control points, a JPEG 2000 file or a photo is not.
 * Codes: DDBT_ERR_INVALIDARGS for a bad argument, DDBT_ERR_NOTFOUND, DDBT_ERR_EXCEPTION for a file
 * that cannot be read (as ddbtBuildCog: one that no reader recognises, a damaged one).
 * @param outOptimized receives the answer (false on an error) */
DDBT_API ddbtErr ddbtIsOptimizedCog(const char *inputPath, bool *outOptimized);

/** The summary of a point cloud (LAS, LAZ and so COPC, PLY, E57, XYZ, PTS) as JSON: {"kind": "las" |
 * "laz" | "ply" | "e57" | "xyz" | "pts", "pointCount", "bounds": [minX, minY, minZ, maxX, maxY, maxZ]
 * (when known), "wkt" (the CRS as the file states it, "" when unknown), "dimensions" (the names
 * PDAL gives them, in its order)}. LAS and LAZ answer from their header (count and bounds); the
 * points of the other formats are read once, on the threads of the library, when the header has no
 * exact count (XYZ, PTS) or `readBounds` asks for bounds the header does not give (PLY, E57, XYZ,
 * PTS).
 * Codes: DDBT_ERR_INVALIDARGS for a bad argument, DDBT_ERR_NOTFOUND, DDBT_ERR_EXCEPTION for a file
 * that cannot be read (as ddbtBuildCopc).
 * @param outJson receives a NUL-terminated string; release it with ddbtFree */
DDBT_API ddbtErr ddbtPointCloudInfo(const char *inputPath, bool readBounds, char **outJson);

/** A batch of points for ddbtReadPoints: `count` points, their coordinates (x, y, z interleaved, in
 * the CRS of the cloud) and, when the cloud has colours, their red, green and blue (16-bit: LAS as
 * stored, 8-bit formats scaled by 257), NULL otherwise. The arrays are valid during the call only.
 * Return 0 to go on, anything else to stop the reading. */
typedef int (*ddbtPointBatchCallback)(uint64_t count, const double *xyz, const uint16_t *rgb, void *userData);

/** Reads every point of a point cloud (LAS, LAZ and so COPC, PLY, E57, XYZ, PTS) in the order of the
 * file, on the threads of the library, and hands them to `batch` one batch at a time, on the calling
 * thread. Codes: DDBT_ERR_INVALIDARGS for a bad argument, DDBT_ERR_NOTFOUND, DDBT_ERR_CANCELED when
 * `batch` stopped the reading, DDBT_ERR_EXCEPTION for a file that cannot be read. */
DDBT_API ddbtErr ddbtReadPoints(const char *inputPath, ddbtPointBatchCallback batch, void *userData);

/** A raster a host reads itself: a GeoTIFF or COG, georeferenced or not, in any CRS, opened with
 * ddbtRasterOpen and released with ddbtRasterClose. A handle may be used by several threads at once. */
typedef struct ddbtRaster ddbtRaster;

/** The type of the samples ddbtRasterRead writes: the type of the file, or converted as GDAL's
 * GDALCopyWords converts them to Float32 or Float64. */
typedef enum ddbtSampleType
{
    DDBT_SAMPLE_NATIVE = 0,
    DDBT_SAMPLE_FLOAT32 = 1,
    DDBT_SAMPLE_FLOAT64 = 2
} ddbtSampleType;

/** Opens a raster (TIFF, BigTIFF). Codes: DDBT_ERR_INVALIDARGS, DDBT_ERR_NOTFOUND,
 * DDBT_ERR_NOT_IMPLEMENTED for a file that is not a TIFF, DDBT_ERR_EXCEPTION for one that cannot
 * be read. Opening the same file version twice shares its parsed state.
 * @param out receives the handle; release it with ddbtRasterClose */
DDBT_API ddbtErr ddbtRasterOpen(const char *path, ddbtRaster **out);

/** ddbtRasterOpenEx flag: the file is opened for this handle alone, outside the shared state of the
 * file, and closed by ddbtRasterClose (ddbtRasterOpen keeps the file open for the next call): for a
 * file the host renames or deletes right after reading it, which Windows refuses while a process
 * holds it open. */
#define DDBT_RASTER_OPEN_PRIVATE 0x1u

/** ddbtRasterOpen with flags (DDBT_RASTER_OPEN_*; 0 is ddbtRasterOpen). Codes as ddbtRasterOpen, and
 * DDBT_ERR_INVALIDARGS for an unknown flag. */
DDBT_API ddbtErr ddbtRasterOpenEx(const char *path, unsigned int flags, ddbtRaster **out);
/** Releases a raster (NULL is accepted). */
DDBT_API ddbtErr ddbtRasterClose(ddbtRaster *raster);

/** What GDAL reports of a raster, as JSON: {"width", "height", "type" (GDAL's name of the data type),
 * "pixelInterleaved", "tiled", "blockWidth", "blockHeight", "overviews" ([[width, height], ...],
 * largest first), "mask" ("allValid" | "perDataset" | "nodata" | "alpha": GDALGetMaskFlags of band 1),
 * "alphaBand" (1-based, 0 when none), "geoTransform" (6 numbers, when it has one), "wkt" (the CRS as
 * WKT1 GDAL, when it has one), "bands" ([{"colorInterp", "nodata" (null for NaN), "scale", "offset", "unit",
 * "description", "metadata" (the "KEY=VALUE" items of the band's default domain), "colorTable" (band 1:
 * [[r, g, b, a], ...] as GDAL gives it)}], each member only when set but "colorInterp" and "metadata")}.
 * @param outJson receives a NUL-terminated string; release it with ddbtFree */
DDBT_API ddbtErr ddbtRasterInfo(const ddbtRaster *raster, char **outJson);

/** The metadata GDAL's GTiff driver reports for a raster, string for string, as JSON:
 * {"domains" (the domains of the dataset GDALGetMetadataDomainList lists, in its order: [{"name", "items"
 * (GDALGetMetadata of the domain: "KEY=VALUE" items, or the one document of an xml: or json: domain)}]: the
 * default domain ("") with the TIFFTAG_* items and AREA_OR_POINT, IMAGE_STRUCTURE, xml:XMP, COLOR_PROFILE, RPC
 * and the domains of the GDAL_METADATA tag), "bands" ([{"domains"}] of each band, alike)}. Not reported: the
 * EXIF and GPS directories, files next to the raster, derived and sub datasets, the reversibility of WebP and
 * JPEG-XL blocks. Read on the first call for a raster (a COG layout check reads the first block offsets).
 * @param outJson receives a NUL-terminated string; release it with ddbtFree */
DDBT_API ddbtErr ddbtRasterMetadata(const ddbtRaster *raster, char **outJson);

/** Reads the window (x, y, width, height) of `bands` (1-based) into bufWidth x bufHeight samples per
 * band, band after band (each plane bufWidth * bufHeight samples, row after row), with GDAL's RasterIO
 * resolution and nearest resampling: the overview GDAL chooses for the downsampling and the source
 * pixel GDAL takes for each buffer pixel. `mask`, when not NULL, receives bufWidth * bufHeight bytes:
 * the per-dataset mask of the file (GDALGetMaskBand when "mask" is "perDataset"), else 255.
 * Codes: DDBT_ERR_INVALIDARGS for a window that is not inside the raster, a bad band, size or type,
 * DDBT_ERR_EXCEPTION for a block that cannot be read. */
DDBT_API ddbtErr ddbtRasterRead(const ddbtRaster *raster, int x, int y, int width, int height,
                                int bufWidth, int bufHeight, const int *bands, int bandCount,
                                ddbtSampleType type, void *out, uint8_t *mask);

/** Reads the window (x, y, width, height) of one level of a raster, pixel for pixel: level 0 is the
 * full resolution, level i the overview "overviews"[i - 1] of ddbtRasterInfo (GDALGetOverview(band,
 * i - 1)), the window in the pixels of that level. `bands`, `type`, `out` and `mask` as for
 * ddbtRasterRead (the mask of the level). Codes: DDBT_ERR_INVALIDARGS for a level the raster does not
 * have, a window that is not inside the level, a bad band or type, DDBT_ERR_EXCEPTION for a block that
 * cannot be read. */
DDBT_API ddbtErr ddbtRasterReadLevel(const ddbtRaster *raster, int level, int x, int y, int width, int height,
                                     const int *bands, int bandCount, ddbtSampleType type, void *out,
                                     uint8_t *mask);

/** The version of the statistics files ddbt and its host write (the sidecar "<raster>.stats.json" and the
 * "sourceStatistics" file of ddbtBuildCog: "version": n). A file of an earlier version was counted with
 * other rules (version 2: an alpha band hid the pixels only when it was GDAL's mask of the other bands, the
 * last of 2 or 4 bands of 8 or 16-bit samples, and only where it was 0) and is not used: the statistics
 * are computed again. */
#define DDBT_STATISTICS_VERSION 3

/** The rule of the pixels the statistics count (ddbtRasterStatistics, the statistics files of
 * ddbtBuildCog), for a raster with an alpha band of any type: a pixel counts only when the raster shows
 * it fully opaque, its alpha equal to the opaque value of the band. That value is the all-ones value
 * 2^n - 1 that holds the largest alpha sample `maximum` of the raster: 255 for an alpha of 0 .. 255 in
 * 8-bit, 16-bit or floating-point samples, 65535 for a 16-bit alpha of 0 .. 65535, 1 for a
 * floating-point alpha of 0 .. 1. NAN when `maximum` is not above 0 (no pixel is opaque).
 * Without an alpha band (and for the alpha band itself) a per-dataset mask decides the same way: a
 * pixel counts only where it is 255. */
static inline double ddbtAlphaOpaqueValue(double maximum)
{
    if (!(maximum > 0.0))
        return NAN;
    const double top = ceil(maximum);
    double opaque = 1.0;
    while (opaque < top)
        opaque = opaque * 2.0 + 1.0;
    return opaque;
}

/** Called by ddbtRasterStatistics and ddbtClipCopc on the calling thread, never concurrently, before the
 * pass, between its units of work (chunks of blocks, nodes) and at its end, with the fraction done (0 to
 * 1). Returns 0 to go on, anything else to stop the pass (which then fails with DDBT_ERR_CANCELED). */
typedef int (*ddbtKeepGoingCallback)(double fraction, void *userData);

/** The exact statistics of bands of a raster: one pass over every pixel of the full resolution (no
 * overview, no sample), all the bands asked in the same decode, the blocks decoded and summed on
 * several threads. The pixels without a value are left out: the NoData value of the band (or the
 * override, compared in the precision of the samples), non-finite samples, and the pixels that are not
 * fully opaque (ddbtAlphaOpaqueValue: an alpha band of any type, for every band but itself; else a
 * per-dataset mask that is not 255). The arithmetic is the one the statistics sidecar of ddbtBuildCog uses
 * (DDBT_STATS_MODE), so the result does not depend on the number of threads; for integer samples it
 * equals the sidecar of the build. Nothing is kept in memory or written.
 * optionsJson (all optional): {"bands": [1-based band, ...] (default every band), "nodata": a number,
 * or "nan" (the NoData value of every band instead of its own), "threads": n (threads of the pass, the
 * calling thread one of them; 0 or absent = the shared pool)}.
 * The output: {"bands": [{"min", "max", "mean", "std", "valid" (pixels with a value), "total" (width x
 * height)} or null (no pixel with a value), one per band asked, in order]}.
 * Codes: DDBT_ERR_INVALIDARGS for a bad argument or option, a band out of range; DDBT_ERR_CANCELED when
 * keepGoing stopped the pass; DDBT_ERR_EXCEPTION for a block that cannot be read.
 * @param keepGoing NULL to never stop
 * @param userData passed to keepGoing
 * @param outJson receives a NUL-terminated string; release it with ddbtFree */
DDBT_API ddbtErr ddbtRasterStatistics(const ddbtRaster *raster, const char *optionsJson, ddbtKeepGoingCallback keepGoing,
                                      void *userData, char **outJson);

/** Fills a window of the raster ddbtWriteRaster writes: the samples of every band of the
 * `width` x `height` pixels at (x, y), of the raster's type in native byte order, interleaved, each
 * row `stride` bytes after the one before.
 * Called one window at a time. Returns 0 to go on, anything else to stop the write (which then
 * fails with DDBT_ERR_EXCEPTION). It may call the library (ddbtRasterRead of a source): a wait
 * of such a call runs only work of that call, never a window of this write or of another one. */
typedef int (*ddbtFillCallback)(void *userData, int x, int y, int width, int height, uint8_t *out,
                                size_t stride);

/** Writes `outputPath`, a tiled GeoTIFF (the COG layout) of bands whose pixels the host
 * computes, as GDAL's GTiff driver writes a raster created band by band (the photometric and
 * ExtraSamples of the colour interpretations, and the interpretations they do not give in GDAL_METADATA, so GDAL
 * reads every band back as named) and given its overviews by GDALBuildOverviews
 * AVERAGE (each level from the one above; an alpha band masks every band, itself included, by GDAL's
 * rule for the last of 2 or 4 bands, a nodata value every band). The output appears whole (temporary + rename), nothing is left on a
 * failure. optionsJson: {"width", "height", "type" (GDAL's name of the type of the samples: "Byte", "UInt16",
 * "Int16", "UInt32", "Int32", "Float32", "Float64"...; "Byte"), "colorInterp" (GDAL's names, one per band: "Red",
 * "Green", "Blue", "Alpha", "Gray", "Undefined"...), "descriptions" (the description of each band, "" for none),
 * the metadata a host copies from its source, written where GTiff writes it: "metadata" (the dataset's items, in order,
 * as [["NAME", "value"], ...]: the TIFFTAG_* items GTiff knows become their TIFF tags, AREA_OR_POINT is the GeoKeys',
 * the others GDAL_METADATA items), "bandMetadata" (the items of each band, the same pairs), "scales" and "offsets"
 * (one number per band; 1 and 0 write nothing), "units" (the unit of each band, "" for none), "xmp" (the XMP packet,
 * TIFFTAG_XMLPACKET); each list of one entry per band names every band or none,
 * "blockSize" (256; a multiple of 16), "codec"
 * ("none" | "deflate" | "lzw" | "zstd"; "deflate"), "predictor" (1 | 2 | 3, 3 for floating-point samples only; 2), "level" (DEFLATE / ZSTD level,
 * 0: GDAL's default), "nodata" (a number, or "nan": the GDAL_NODATA of the bands; a value Byte holds masks its pixels in the
 * overviews, any other masks nothing and is cast to 8 bits as GDAL's overviews cast it), "mask" (true: an internal 1-bit mask, which the host fills as one more sample after the
 * bands of each pixel, 0 where it is transparent; the bands' overviews honour it, and its own are 255 wherever a
 * pixel they cover is not 0), "overviewFactors" ([2, 4, ...]: level i is
 * ceil(width / f) x ceil(height / f); for 8-bit bands only; a band with a "colorTable" ([[r, g, b] or [r, g, b, a], ...]: the
 * colour table of band 1) gets GDAL's average of a palette band, the colours of the pixels averaged and the nearest entry of
 * the table, for one band without "mask", unless the table is the identity), "geoTransform" (6 numbers), "geoKeysFrom" (a GeoTIFF whose
 * CRS, its GeoKeys as they are, the output takes) or "crs" (a CRS with an EPSG code, any text PROJ reads: GDAL's
 * GeoKeys of EPSG:3857 and EPSG:4326, the code of another), "memoryMb" (pipeline budget, 2048)}.
 * progress: phases "overviews", "compressing". */
DDBT_API ddbtErr ddbtWriteRaster(const char *outputPath, const char *optionsJson, ddbtFillCallback fill,
                                 void *fillUserData, ddbtProgressCallback progress, void *progressUserData);

/** Warps a raster into memory on a grid the host gives, as gdalwarp -of MEM -t_srs -te [-te_srs] -ts -r
 * [-b] [-dstalpha] [-dstnodata] makes it, from the overview gdalwarp picks (-ovr AUTO). optionsJson:
 * {"targetCrs" (any text PROJ reads), "extent" ([min x, min y, max x, max y]), "extentCrs" (optional, any
 * text PROJ reads: the extent is in it, bounded in the output's CRS as gdalwarp bounds it), "width", "height", "resampling" ("bilinear" | "nearest"), "bands"
 * ([1-based], optional: every band but a last alpha band), "dstAlpha" (bool), "dstNodata" (number), "outputType" (-ot: GDAL's name of
 * a type; warped in the union of it and the source's type), "noSrcAlpha" (-nosrcalpha: a last alpha band is warped as
 * data), "setColorInterp" (-setci: the bands named as their source bands)}.
 * outJson: {"width", "height", "bands", "type" (GDAL's name), "geoTransform", "wkt", "colorInterp" ([...]),
 * "nodata" (of every band but the alpha band, when the output has one; null for NaN), "alphaBand" (1-based, 0 when none),
 * "colorTable" (the colour table of band 1 of the source, which band 1 of the output takes: [[r, g, b, a], ...]), "sourceLevel" (0: the raster, i: its
 * overview i - 1)}; outPixels: the samples of every band, band after band, rows of width samples (release
 * both with ddbtFree). */
DDBT_API ddbtErr ddbtWarpRaster(const char *inputPath, const char *optionsJson, char **outJson, uint8_t **outPixels,
                                size_t *outSize);

/** Build a Cloud Optimized Point Cloud (COPC).
 * @param inputPath source point cloud
 * @param outputPath destination file
 * @param optionsJson JSON object with options, or NULL / "" for the defaults
 * @return DDBT_ERR_NONE on success, an error otherwise */
DDBT_API ddbtErr ddbtBuildCopc(const char *inputPath, const char *outputPath, const char *optionsJson);

/** ddbtBuildCopc with progress: phases "planning", "reading", "building", "writing".
 * @param progress NULL for none
 * @param userData passed to progress */
DDBT_API ddbtErr ddbtBuildCopc2(const char *inputPath, const char *outputPath, const char *optionsJson,
                                ddbtProgressCallback progress, void *userData);

/** Cuts a plain LAZ file out of a COPC: the points inside (or outside) boxes, at full resolution
 * (every level of detail), as LAS 1.4 compressed as LAZ with the point format, scale, offset, global
 * encoding, CRS records, extra-bytes descriptors, system identifier, generating software and
 * creation date of the COPC, and a header that holds the point count, the points by return and the
 * bounds of the points written; no COPC info and no hierarchy. Every field of a written point
 * (extra bytes included) is the one of the COPC. The output appears whole (temporary + rename) at
 * outputPath, which is replaced; on any failure nothing is left.
 * A point p is inside a box of centre c and edges a1, a2, a3 when |(p - c) . ai| <= |ai|^2 / 2 for
 * each i, in double precision on the scaled coordinates (X * scale + offset).
 * optionsJson: {"keep": "inside" | "outside" (required), "match": "any" (inside at least one box) |
 * "all" (inside every box; "any"), "boxes": [{"center": [x, y, z], "axes": [[x, y, z], [x, y, z],
 * [x, y, z]]}, ...] (required: 1 to 64 boxes, finite numbers in the coordinates of the COPC, each edge
 * with its full length and a length), "maxBytes" (optional: no limit; a whole number of bytes), "threads"
 * (threads of the pass, the calling thread one of them; 0 or absent = the shared pool)}. An unknown
 * option is refused. The output is the same bytes whatever the number of threads.
 * outJson: {"points" (written), "sourcePoints" (in the COPC), "bytes" (size of the file)}.
 * Codes: DDBT_ERR_INVALIDARGS for a bad argument or option, DDBT_ERR_NOTFOUND for an input that does not
 * exist, DDBT_ERR_REFUSED when no point is written ("No point of the cloud matches the clip volumes."
 * for the points inside; "Every point of the cloud matches the clip volumes: nothing is left to export."
 * for the points outside) or when the points outside are all the points ("No point of the cloud matches
 * the clip volumes."), DDBT_ERR_TOO_LARGE when the file would take more than maxBytes, DDBT_ERR_NO_SPACE
 * when the disk is full, DDBT_ERR_CANCELED when progress stopped the clip.
 * @param progress NULL to never stop. Called on the calling thread, never concurrently, before the clip and
 *                 after each level-of-detail node, with the fraction of the points of the COPC read (0 to 1);
 *                 a non-zero return stops the clip at the next node (DDBT_ERR_CANCELED)
 * @param userData passed to progress
 * @param outJson receives a NUL-terminated string; release it with ddbtFree */
DDBT_API ddbtErr ddbtClipCopc(const char *inputPath, const char *outputPath, const char *optionsJson,
                              ddbtKeepGoingCallback progress, void *userData, char **outJson);

/** Process-wide settings of a host that embeds ddbt, as a JSON object; every member optional,
 * the others keep their value. Checked whole before anything changes.
 *   "projDataDir": folder of proj.db for the transforms created from now on ("" = the default
 *                  search: DDBT_PROJ_DATA, the build's PROJ data, then PROJ's own, PROJ_DATA)
 *   "threads": workers of the shared pool (0 = one per CPU); only before the first build or tile
 *              (DDBT_ERR_EXCEPTION afterwards, nothing changed)
 *   "blockCacheMb", "tileCacheMb": decoded-block and encoded-tile caches of the raster tiler
 *   "copcNodeCacheMb", "copcTileCacheMb": decoded-node and encoded-tile caches of the point-cloud
 *                  tiler (MiB, 0 = no cache)
 *   "copcTileMaxPoints": the most points one point-cloud tile reads (default 4000000,
 *                  DDBT_COPC_TILE_MAX_POINTS; 0 = no limit); past it, the tile reads the deepest
 *                  levels of detail inside its window that fit (at least the root). A tile or
 *                  thumbnail of a cloud whose root node holds more points is DDBT_ERR_REFUSED,
 *                  the root not read
 *   "copcTileMaxNodePoints": the most points of a node a point-cloud tile reads, the root
 *                  excepted (default 1000000, DDBT_COPC_TILE_MAX_NODE_POINTS; 0 = no limit);
 *                  larger nodes are left out and never cached. A change of either limit drops
 *                  the point-cloud tiles cached under the old one
 *   "copcTilerMode": "compat" (DroneDB 2.4.1's tiles), "hybrid" or "modern"
 *   "copcBuildMemMb": memory cap of COPC builds that do not give one (0 = the default:
 *                  DDBT_COPC_BUILD_MEM_MB, else 4 GiB, at most half the memory)
 * These settings win over the DDBT_* environment variables.
 * @return DDBT_ERR_INVALIDARGS for a malformed or unknown setting */
DDBT_API ddbtErr ddbtConfigure(const char *configJson);

/** The process-wide settings in effect, as the JSON object ddbtConfigure takes, with every
 * setting: those the host set, else those of the environment or the defaults ("threads" the
 * workers of the shared pool, "copcBuildMemMb" the memory cap in effect, the cache budgets in
 * whole MiB).
 * @param outJson receives a NUL-terminated string; release it with ddbtFree */
DDBT_API ddbtErr ddbtGetConfig(char **outJson);

/** The bounds and zoom range of a tile input, as DroneDB's tilers compute them when they open
 * it: {"type": "raster" | "pointcloud", "minX", "minY", "maxX", "maxY" (EPSG:3857 metres),
 * "minZoom", "maxZoom"}. A COPC file (a name ending in ".copc.laz") is a point cloud, in the
 * process-wide tile mode; anything else a raster.
 * @param tileSize tile size in pixels (a power of two)
 * @param outJson receives a NUL-terminated string; release it with ddbtFree
 * @return codes as ddbtMemoryTileFmt */
DDBT_API ddbtErr ddbtTileInfo(const char *inputPath, int tileSize, char **outJson);

/** Closes the files the tilers keep open between calls (the shared sources of rasters and point
 * clouds), so that the host can delete or replace them on any platform and release its own file
 * handles at once (DDBReleaseConnections). A file in use by a call that is running closes when that
 * call returns; the next tile of a file opens it again. The decoded-block, node and encoded-tile
 * caches are kept: their entries belong to a file version and stay valid. */
DDBT_API ddbtErr ddbtReleaseSources(void);

/** Range reads of remote inputs, done by the host (with its HTTP client, proxy, certificates and
 * credentials): the point-cloud tiler (ddbtMemoryTileFmt, ddbtTileInfo) reads a COPC at an
 * http:// or https:// URL through them. Without a reader such a URL is DDBT_ERR_NOT_IMPLEMENTED.
 * Both callbacks may run concurrently on several threads, also after ddbtSetRemoteReader replaced
 * the reader for the calls that started before. They return DDBT_ERR_NONE, DDBT_ERR_NOTFOUND when
 * the object does not exist, or another code; on an error they may write a NUL-terminated reason
 * (truncated to errorSize bytes) into error.
 *   stat: the size of the object and its version (an ETag or Last-Modified value, "" when the
 *         server gives none; NUL-terminated, at most versionSize bytes with the NUL). Called once
 *         per tile: a new size or version opens the object again.
 *   read: exactly size bytes at offset into buffer. */
typedef struct ddbtRemoteReader
{
    uint32_t structSize; /* sizeof(ddbtRemoteReader) */
    ddbtErr (*stat)(const char *url, uint64_t *outSize, char *version, size_t versionSize, char *error,
                    size_t errorSize, void *userData);
    ddbtErr (*read)(const char *url, uint64_t offset, uint8_t *buffer, size_t size, char *error, size_t errorSize,
                    void *userData);
    void *userData;
} ddbtRemoteReader;

/** Sets the remote reader of the process (its fields are copied), or removes it (NULL).
 * @return DDBT_ERR_INVALIDARGS when structSize is too small or a callback is NULL */
DDBT_API ddbtErr ddbtSetRemoteReader(const ddbtRemoteReader *reader);

/** Information about the build and the CPU dispatch, as a JSON object (Highway targets
 * compiled in, supported by this CPU, and the one selected at runtime).
 * @param outJson receives a NUL-terminated string; release it with ddbtFree */
DDBT_API ddbtErr ddbtCpuInfo(char **outJson);

#ifdef __cplusplus
}
#endif

#endif /* DDBT_H */
