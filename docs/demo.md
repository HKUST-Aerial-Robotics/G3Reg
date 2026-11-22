## Demo

Run the examples from the G3Reg repository directory. Each command writes its
PCD outputs and `Log/demo/preview.html`. Open the HTML file in a browser to
rotate or zoom the two displayed point clouds.

### Debug segmentation

```sh
./bin/demo_seg configs/apollo_lc_bm/gem_pagor.yaml examples/data/velodyne/source.pcd
```

The PCD outputs are `source_colored.pcd` and `quadric_colored.pcd`.

### Register Livox scans

```sh
./bin/demo_reg configs/hit_ms/gem_pagor.yaml examples/data/livox/source.pcd examples/data/livox/target.pcd
```

### Register Velodyne scans

```sh
./bin/demo_reg configs/apollo_lc_bm/gem_pagor.yaml examples/data/velodyne/source.pcd examples/data/velodyne/target.pcd
```

Both registration examples print the estimated transformation and write
`source_transformed.pcd` and `target.pcd`.
