# Stray points of the modern point-cloud tiles: the study

Modern tiles draw each point as a disc whose radius follows the spacing of the points around it
(`SplatRasterizer::ResolveAdaptive`). A few points apart from the cloud (over a tree, beside a road)
would grow discs as wide as the gap around them, so the rasterizer draws them at the 13-pixel disc instead:
the stray rule (`rasterizer.h`, `kOutlierSpacingRatio`, `kStrayGroup`, `DemoteOutliers`). This folder
measures that rule on many clouds, so that it is checked against clouds of every kind and not tuned to
one.

## What is measured

For each cloud of `clouds.tsv` and each of its zooms (`zooms.py`: the zoom the map opens on it at,
fitted in 1000 px, the next one for a large cloud, and 18 to 20), `measure.py` renders the 256 px tiles
over the cloud (at most 16 x 16 tiles around its centre) and the 512 px tiles of the zoom below over the
same pixels. It also renders the points (one pixel each) and the cloud's spacing at each pixel (the
library's own, through `study.patch`). `analyse.py` then counts, leaving out a border of 40 px:

- **blobs**: regions of one colour that hold at most 3 points (a disc, or the discs of a small group of one
  colour) whose equivalent diameter is more than twice the disc of a regular point at that place
  (2 x max(2, 0.8 x spacing) + 1 px), wherever they are, with the diameter of the largest
  (`blobs(diameter)`);
- **h**, holes: pixels of the cloud's regular coverage that a rule leaves transparent inside an area the
  cloud encloses (a transparent area of at most 5000 px that does not touch the border). The regular
  coverage is the discs of the regular points (4th neighbour within 4 spacings of their place), capped at
  twice the spacing. So a pixel that a disc as wide as a gap happened to cover, freed into the gap or
  beside the cloud, is no hole;
- **d**, tile disagreement: pixels where the 512 px tiles differ from the 256 px tiles of the next zoom.
  The tiles of a zoom must agree with each other.

Each cell of the table sums the zooms of the cloud.

## Running it

```sh
STUDY_LIB=<build of branch outlier-groups> SPACING_LIB=<rule build with study.patch> \
RULE_LIB=<libddbt.so to measure> DDBT_BIN=<ddbt CLI> OUT=/some/scratch ./run.sh
```

`run.sh` builds the COPC of every cloud that is not one into `$OUT` (the clouds are not in the
repository: their paths are those of the machine the study was made on), renders every rule, and
prints the table. No CRS (bella-ciao, Rue_Turu_9, 19GZ2): no tiles, left out. `crop.py` draws the tiles
around a pixel of a zoom, for a look at a place before and after.

## Results (ddb-tilers 0.16.2)

Columns: no rule; the rule of 0.16.1 (the limit from the median of each tile); the first rule of 0.16.2
(af9b258: a lone point kept its disc when the cloud surrounded it); the rule of 0.16.2.

| cloud (zooms, regular px) | no rule | 0.16.1 | first rule of 0.16.2 | 0.16.2 |
|---|---|---|---|---|
| aukerman (z18-20, 6.2M) | 184(64) h0 d3782 | 151(64) h0 d3782 | 144(34) h0 d3626 | 136(20) h0 d3626 |
| autzen (z16-20, 41.3M) | 630(59) h1 d34332 | 591(59) h50 d37191 | 602(48) h1 d34343 | 571(48) h1 d34343 |
| brighton (z18-20, 0.5M) | 7(48) h0 d470 | 6(22) h0 d470 | 4(18) h0 d470 | 4(18) h0 d470 |
| bush (z18-21, 0.1M) | 9(26) h0 d23 | 7(22) h0 d23 | 9(26) h0 d23 | 7(19) h0 d23 |
| complex (z16-19, 29.4M) | 50(16) h0 d42998 | 50(16) h0 d42998 | 50(16) h0 d23709 | 50(16) h0 d23709 |
| e5 (z16-19, 29.4M) | 35(16) h0 d42352 | 35(16) h0 d42352 | 35(16) h0 d22932 | 35(16) h0 d22932 |
| jwcate (z18-20, 3.9M) | 35(32) h0 d2086 | 34(32) h0 d2086 | 32(26) h0 d2089 | 31(18) h0 d2089 |
| jwcateodm (z18-20, 3.9M) | 31(32) h0 d1964 | 29(32) h0 d1964 | 27(26) h0 d1976 | 26(18) h0 d1976 |
| lewis (z16-19, 6.5M) | 494(64) h0 d6346 | 411(62) h15 d18746 | 433(64) h0 d6354 | 403(64) h4 d6323 |
| lhd0658 (z16-20, 40.6M) | 20(14) h2 d140494 | 20(14) h2 d140494 | 20(14) h2 d140484 | 20(14) h2 d140484 |
| lhd0943 (z16-20, 23.9M) | 61(66) h6 d7441 | 62(71) h5953 d57904 | 58(60) h6 d5588 | 56(51) h2630 d5182 |
| ndsm (z18-20, 1.0M) | 0(0) h0 d94 | 0(0) h0 d94 | 0(0) h0 d94 | 0(0) h0 d94 |
| ndtm (z18-20, 0.8M) | 55(46) h0 d109 | 36(26) h0 d109 | 45(46) h0 d106 | 33(18) h0 d106 |
| nonrgb (z16-20, 41.3M) | 155(56) h4 d11790 | 145(38) h32 d13991 | 145(28) h4 d11771 | 149(28) h4 d11777 |
| rovereto (z18-20, 3.9M) | 0(0) h0 d3345 | 0(0) h0 d3345 | 0(0) h0 d3348 | 0(0) h0 d3348 |
| toledo (z18-20, 8.9M) | 187(64) h0 d4884 | 170(64) h0 d5238 | 166(34) h0 d4890 | 156(26) h0 d4890 |
| usgs2016 (z16-20, 30.0M) | 28(74) h10 d1124 | 21(64) h8054 d36716 | 16(42) h20 d2432 | 14(58) h2306 d1932 |
| usgs2021 (z18-20, 17.6M) | 0(0) h0 d850 | 0(0) h107346 d67136 | 0(0) h10 d1235 | 0(0) h48902 d1246 |
| waterbury (z16-20, 25.4M) | 219(64) h0 d24762 | 186(64) h67 d24762 | 196(36) h0 d24733 | 169(19) h2 d24733 |

Against 0.16.1, the rule of 0.16.2:

- **Tile agreement:** the tiles disagree on as few pixels as without a rule, or fewer. For example 5182
  against 57904 px on IGN 0943, 1932 against 36716 on USGS, and 6323 against 18746 on lewis.
- **Holes:** fewer or as many everywhere. For example 2630 against 5953 px on IGN 0943, 2306 against
  8054 on USGS, and 48902 against 107346 on 342500e. The spacing of that cloud is off: its octree puts
  4.5M points in 6 nodes, so its regular coverage counts every point.
- **Blobs:**
  - Lone points and groups of fewer than 6 keep the base disc wherever they are.
  - Aukerman's largest is 18, 18 and 20 px at z18, z19 and z20 (34, 26 and 64 with 0.16.1). The 25 px
    and 28 px blobs of the canopy gaps found in QA are gone.
  - jwcate's largest is 18 px (32 with 0.16.1).
- **Where it keeps more than the first rule of 0.16.2:** a few holes on the airborne lidars (IGN 0943
  2630 px, USGS 2306). These are lone points and pairs in the gaps of sparse returns, which no longer
  fill them.

A ratio of 2 instead of 4 also takes the discs of 11 to 19 px around lone points in dense places, but
it leaves holes in sparse surfaces: 571699 px on IGN 0943 and 503998 on USGS. 4 stays.

Tile cost: the anchor pad is one search wider (112 px instead of 72), so a modern tile reads and measures
more anchors. Per 256 px tile, with the pool of 28 threads (0.16.1, then 0.16.2): aukerman z20 2.3 / 3.0 ms,
IGN z19 1.5 / 2.2, USGS z20 1.5 / 3.1, toledo z20 2.3 / 3.1, autzen z19 1.9 / 2.5.
