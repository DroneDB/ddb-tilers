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
same pixels. `analyse.py` then counts, against the same tiles drawn without any stray rule:

- **blobs**: opaque islands of 200 to 20000 px that hold at most 12 points, a few points drawn as large
  discs apart from the cloud, with the equivalent diameter of the largest (`blobs(diameter)`);
- **h**, new holes: pixels opaque without a rule that the rule leaves transparent and enclosed (in a
  transparent area of at most 5000 px that does not touch the edge of the rendered window);
- **d**, tile disagreement: pixels where the 512 px tiles differ from the 256 px tiles of the next zoom.
  The tiles of a zoom must agree with each other.

Each cell of the table sums the zooms of the cloud.

## Running it

```sh
STUDY_LIB=<libddbt.so that reads DDBT_OUTLIER_VARIANT> RULE_LIB=<libddbt.so to measure> \
DDBT_BIN=<ddbt CLI> OUT=/some/scratch ./run.sh
```

`STUDY_LIB` is a build of the branch `outlier-groups`. Its `DDBT_OUTLIER_VARIANT` selects:

- -2: every anchor as one pixel (the points of an island);
- -1: no rule;
- 0: the rule of 0.16.1;
- 5: groups against the limit of each tile.

`run.sh` builds the COPC of every cloud that is not one into `$OUT` (the clouds are not in the
repository: their paths are those of the machine the study was made on), renders every rule, and
prints the table. No CRS (bella-ciao, Rue_Turu_9, 19GZ2): no tiles, left out.

## Results (ddb-tilers 0.16.2)

Columns: no rule; the rule of 0.16.1 (the limit from the median of each tile, and a stray with 2 others
within its distance kept); groups against the limit of each tile; the rule of 0.16.2 (the limit from the
cloud's spacing where the point is; small groups, by size or span; not inside the cloud).

| cloud (zooms, opaque px) | no rule | 0.16.1 | groups, tile limit | 0.16.2 |
|---|---|---|---|---|
| aukerman, ODM park (z18-20, 6.2M) | 21(65) h0 d3782 | 16(65) h314 d3782 | 14(54) h315 d3646 | 12(24) h317 d3626 |
| autzen, airborne lidar, feet (z16-20, 42.7M) | 4(26) h0 d34332 | 2(26) h3081 d37191 | 1(16) h3810 d37338 | 4(29) h673 d34343 |
| brighton, ODM beach (z18-20, 0.5M) | 4(48) h0 d470 | 3(42) h0 d470 | 1(19) h0 d470 | 1(19) h0 d470 |
| bush, ODM (z18-21, 0.1M) | 2(18) h0 d23 | 2(18) h0 d23 | 2(18) h0 d23 | 2(18) h0 d23 |
| complex, photogrammetry (z16-19, 30.1M) | 0(0) h0 d42998 | 0(0) h0 d42998 | 0(0) h0 d42998 | 0(0) h0 d23709 |
| e5, fixture, PDRF 8 (z16-19, 30.1M) | 0(0) h0 d42352 | 0(0) h0 d42352 | 0(0) h0 d42352 | 0(0) h0 d22932 |
| jwcate, ODM (z18-20, 3.9M) | 1(17) h0 d2086 | 1(17) h2 d2086 | 1(17) h0 d2086 | 1(17) h0 d2089 |
| jwcate odm_georeferenced_model (z18-20, 3.9M) | 1(42) h0 d1964 | 1(42) h1 d1964 | 0(0) h0 d1964 | 0(0) h0 d1976 |
| lewis, ODM (z16-19, 6.6M) | 73(76) h0 d6346 | 70(76) h915 d18746 | 68(76) h919 d21610 | 58(76) h1 d6354 |
| IGN LiDAR HD 0658_6859 (z16-20, 42.0M) | 1(19) h0 d140494 | 1(19) h133 d140494 | 1(19) h133 d140494 | 1(19) h0 d140484 |
| IGN LiDAR HD 0943_6539 (z16-20, 25.8M) | 60(95) h0 d7441 | 65(95) h22166 d57904 | 84(95) h27086 d136579 | 63(89) h2048 d5588 |
| NorthPoint DSM points (z18-20, 1.0M) | 0(0) h0 d94 | 0(0) h0 d94 | 0(0) h0 d94 | 0(0) h0 d94 |
| NorthPoint DTM points (z18-20, 0.9M) | 3(47) h0 d109 | 2(44) h452 d109 | 0(0) h452 d109 | 2(47) h2 d106 |
| autzen without colours (z16-20, 42.7M) | 2(30) h0 d11790 | 3(18) h2866 d13991 | 3(18) h3434 d15494 | 3(30) h1398 d11771 |
| Rovereto, street (z18-20, 3.9M) | 0(0) h0 d3345 | 0(0) h0 d3345 | 0(0) h0 d3345 | 0(0) h0 d3348 |
| toledo, ODM town (z18-20, 8.9M) | 11(42) h0 d4884 | 13(42) h72 d5238 | 14(23) h473 d5087 | 12(22) h8 d4890 |
| USGS 11SMS46053676 (z16-20, 33.2M) | 38(99) h0 d1124 | 50(95) h57672 d36716 | 58(95) h58176 d80791 | 42(64) h7418 d2432 |
| airborne lidar 342500e_3046000n (z18-20, 17.9M) | 3(98) h0 d850 | 6(98) h107652 d67136 | 6(98) h151604 d74373 | 3(98) h10 d1235 |
| waterbury, lidar over water (z16-20, 26.0M) | 13(65) h0 d24762 | 10(65) h1583 d24762 | 7(25) h1587 d24762 | 11(45) h394 d24733 |

Against 0.16.1, the rule of 0.16.2:

- **Holes:** it leaves fewer holes in every cloud but aukerman, where they are equal (317 and 314 px,
  out of 6.2M). On the airborne lidar the gain is large: 2048 against 22166 px (IGN 0943), 7418 against
  57672 (USGS), 10 against 107652.
- **Tile agreement:** the 512 px and 256 px tiles disagree on as few pixels as without a rule, or fewer.
  Against 0.16.1: 5588 against 57904 px, 2432 against 36716, 6354 against 18746. The two photogrammetry
  scenes go from 43000 to 23000 px, because the wider anchor pad changes the reads at the tile edges.
- **Aukerman's blobs:** their largest disc goes from 65 to 24 px. At z18, where the map opens on it, the
  three blobs of 42, 38 and 30 px are gone. jwcate's 42 px blob is gone too.
- **Where it keeps more than 0.16.1:** a few blobs inside the airborne lidars (autzen 29 px against 26;
  its copy without colours 30 against 18; the DTM 47 against 44, all as without a rule). Those points sit
  in a gap that the cloud surrounds on every side. The rule keeps them, so that the sparse parts of a
  cloud have no holes.

Tile cost: the anchor pad is one search wider (112 px instead of 72), so a modern tile reads and measures
more anchors. Per 256 px tile, with the pool of 28 threads: aukerman z20 5.0 ms (3.8 before), IGN z19 3.4
(2.4), USGS z20 4.8 (2.3), toledo z20 4.6 (3.3), autzen z19 3.9 (2.8).
