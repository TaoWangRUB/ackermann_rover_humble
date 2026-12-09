# One outline of the semantic map, seen from above (EgoSemanticMap). Same
# fields as EgoSemanticShape in proto/rover_health.proto.
string kind               # "line", "stop_line", "lane_centre", "junction_path", "bay",
                          # "floor", "obstacle", "marker", "place" (the source's marker ns)
string label              # may be empty
uint32 rgb                # 0xRRGGBB as the source gave it
float32 width             # [m] the source's scale.x; 0 when not given
# x0, y0, x1, y1, ... in EgoSemanticMap.frame_id, metres. An outline whose
# last point repeats its first is closed (an area).
float32[] xy
