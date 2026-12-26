# Map Widget

The map component of the GUI is based on [maplibre-native](https://maplibre.org/projects/native/).

maplibre-native's documentation is somewhat lacking, so you will need to get comfortable reading & navigating through its source code.
It's not particularly fun, but there really isn't any better way to do this.

The maplibre implementation uses a custom platform in order to integrate it with imgui,
which means we have our own frontend & backend implementation.

We have a custom style (`foc2-gui/resources/style.json`) which gets tiles from [MapTiler](https://maptiler.com/) and [VersaTiles](https://versatiles.org/).
In order to run the program you need a [MapTiler API key](https://docs.maptiler.com/guides/developer/credentials/api-key/)[^maptiler-cost],
which you need to specify using the `MAPTILER_API_KEY` environment variable.
If you do not provide this variable, then the application will not launch.

[^maptiler-cost]: You can create a MapTiler account and get an API key for completely free.

## Updating Maplibre

Periodically, go and update the tag used for maplibre in `foc2-gui/external/maplibre.cmake`.\
You can find the list of git tags on the [maplibre-native releases page](https://github.com/maplibre/maplibre-native/releases),
select one which starts with `core-`.

## Layers

We have a handful of custom layers in order to integrate the map with ROS features.

### ArUco Detections Layer

This layer displays any detected ArUco tags from the `/aruco_detections` topic.
It persists detected tags, so even if the tag goes out of view, it will still be shown in the map.

### NavSat Fix Layer

This layer is used to display the current GPS coordinates of the robot in the map.

### Nav2 Path Layer

This layer displays the current nav2 navigation plan path.

