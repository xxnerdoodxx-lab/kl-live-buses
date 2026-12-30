# KL live buses

A live 3D map of Rapid KL and MRT feeder buses. It estimates where each bus is between updates and gets corrected by the real positions.

* `index.html`: the map
* `collect.js`: the robot that watches the buses for 2 hours each time GitHub starts it and learns route paths and speeds
* `routes.json`: official bus route lines from data.gov.my, with stretches that left the road repaired using OpenStreetMap (© OpenStreetMap contributors, ODbL)
* `places.json`: searchable places, made from the official bus stop names
* `roads.js`: keeps the buses on the streets, using the road lines in the map tiles
* `shared.js`: the feed reader and estimator used by both
* `data` branch: `learned.json`, what the robot has learned, with an error score for each session
* Backups: the last 7 days in `backups/` on the `data` branch, the last 8 weeks in `weekly/` on the main branch

Bus data: [data.gov.my](https://developer.data.gov.my). Map: OpenFreeMap, OpenMapTiles, OpenStreetMap contributors.
