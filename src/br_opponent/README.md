# br_opponent

The other team in the Gazebo match. It uses our own planner, router and time model for the other side of the field
(`br_sim` `SimPlayer`), and only its pose and its blocks are simulated: no lidar, no camera, no Cartographer, no tracker.
So it is cheap, but it always knows where it is and never hits anything.

```
ros2 launch br_gazebo br_drive_gazebo.launch.xml opponent:=true opponent_level:=normal
```

| Topic / service | |
|---|---|
| `/br/world` in | match clock, our towers and the spot where our robot works |
| `/br_opp/pose` out | pose of the opponent robot, 50 Hz |
| `/br_opp/world` out | its world, spot names as we use them |
| `/br/set_world_fact` client | tells our autonomy the new layers on the shared spots (`tell_autonomy`) |

| Parameter | Default | |
|---|---|---|
| `team` | blue | our team, the opponent is the other one |
| `level` | normal | slow (0.7 x speed, more failures), normal, strong (1.3 x speed, fewer failures), all placeholder |
| `seed` | 1 | same seed: same times and failures |
| `csv_file` | "" | every event with both scores |

Not done yet: it does not flip our Sky blocks, and our robot does not see it (the autonomy just gets the towers).
The real robot must find that out with its own sensors.
It plays like us, a real team may play in another way.
