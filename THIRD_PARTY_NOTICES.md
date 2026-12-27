# Bundled data and development tools

## Hubli–Dharwad road network

The [GeoJSON road database](mobile/assets/regions/hubli_dharwad.geojson) contains data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright) under the [Open Database License 1.0](https://opendatacommons.org/licenses/odbl/1-0/). The [import script](tools/fetch_hubli_roads.py) selects road features, rounds coordinates and removes consecutive duplicate points. The distributed GeoJSON is the processed database.

## Coventry test data

The [Coventry manifest](mobile/assets/regions/manifest.json) identifies the synthetic route and replay as [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). It credits the ISRO SIH 26168 Synthetic Evaluation Benchmark / OpenStreetMap Contributors. The [generator](tools/phase7/generate_phase7_assets.py) constructs the test trajectory and grid. The Hubli–Dharwad database has its own license as described above.

## Open GSD

The [installed development files](.agents/gsd-file-manifest.json) include [GSD Core 1.13.0](https://github.com/open-gsd/gsd-core/tree/v1.13.0) in `.agents/`.

```text
MIT License

Copyright (c) 2026 Open GSD

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
