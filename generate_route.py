import csv
import enum
import math
import numpy as np

def _convert(value: str):
    try:
        return int(value)
    except:
        pass
    try:
        return float(value)
    except:
        pass
    return value


def read_csv(file_path: str) -> list[dict]:
    with open(file_path, newline="") as f:
        reader = csv.DictReader(f)
        return [{k: _convert(v) for k, v in row.items()} for row in reader]


import os
os.chdir(r"C:\Users\davor\AppData\Local\BeamNG\BeamNG.drive\current\mods\unpacked\autopilot_probe\ref")
# Read the raw route (ALL points, including the interpolated start/destination) and
# the graph. Nodes/edges are read BEFORE matching (matching needs the node table).
raw_route = read_csv(r"current_route.csv")
map_nodes = read_csv(r"graph_nodes.csv")
map_edges = read_csv(r"graph_edges.csv")

# Remove duplicate entries by eId (each physical edge is stored twice)
seen_eids = set()
deduped_edges = []
for edge in map_edges:
    eid = edge["eId"]
    if eid not in seen_eids:
        seen_eids.add(eid)
        deduped_edges.append(edge)
map_edges = deduped_edges

# --- node matching (mirrors routeBuilder.lua matchRoute) ---------------------
# Keep a route point only if its nearest graph node is within MATCH_MAX. The
# interpolated start/destination points are a few m off and are dropped here; the
# destination is re-appended after baking. Per-point diagnostics feed export_route_csv.
MATCH_MAX = 0.05
coarse_route = []   # matched points: {x,y,z,nodeId}, in route order
match_diag = []     # (nearestNodeId, dist, kept) per raw point
for p in raw_route:
    best, best_d2 = None, float("inf")
    for n in map_nodes:
        dx, dy = n["x"] - p["x"], n["y"] - p["y"]
        d2 = dx * dx + dy * dy
        if d2 < best_d2:
            best_d2, best = d2, n
    dist = math.sqrt(best_d2) if best is not None else -1.0
    kept = best is not None and dist <= MATCH_MAX
    match_diag.append((best["id"] if best is not None else "?", dist, kept))
    if kept and best is not None:
        coarse_route.append({"x": p["x"], "y": p["y"], "z": p["z"], "nodeId": best["id"]})

# The true final destination (last raw route point), re-appended after baking.
raw_destination = raw_route[-1]

# Adjacency (both directions) for the export's linkToPrevKept continuity column.
_adj = set()
for e in map_edges:
    _adj.add((e["inNode"], e["outNode"]))
    _adj.add((e["outNode"], e["inNode"]))


# Find connected edges of a given node
# Note that this function cannot handle one-way edges with lanes=="-",
# but that format never appear in the given dataset, so it should be fine
def get_node_connections(node_id: str) -> tuple[list[dict], list[dict], list[dict]]:
    incoming_edges = [] # Can drive from these edges into node_id
    outgoing_edges = [] # Can drive from node_id into these edges
    bidirect_edges = [] # Can drive either way
    for edge in map_edges:
        if edge["inNode"] == edge["outNode"]:
            raise AssertionError("inNode and outNode cannot be the same.")
        if not isinstance(edge["inNode"], str):
            raise TypeError("inNode must be of type: str.")
        if not isinstance(edge["outNode"], str):
            raise TypeError("outNode must be of type: str.")
        if edge["inNode"] == node_id:
            if "-+" in edge["lanes"] or "+-" in edge["lanes"]:
                bidirect_edges.append(edge)
            else:
                outgoing_edges.append(edge)
        elif edge["outNode"] == node_id:
            if "-+" in edge["lanes"] or "+-" in edge["lanes"]:
                bidirect_edges.append(edge)
            else:
                incoming_edges.append(edge)
    return incoming_edges, outgoing_edges, bidirect_edges


# Enum for 4 possible node types
class node_type(enum.IntEnum):
    ROAD = 0 # 2 connected edges with same lanes
    LANE_ADJ = enum.auto() # 2 connected edges with different lanes
    JUNCTION = enum.auto() # 3 or more connected edges
    END = enum.auto() # One connected edge


# Classifies the type of a given node
def get_node_type(node_id: str) -> node_type:
    # Count in/out/bidirectional edges
    incoming_edges, outgoing_edges, bidirect_edges = get_node_connections(node_id)
    num_in_edges = len(incoming_edges)
    num_out_edges = len(outgoing_edges)
    num_bi_edges = len(bidirect_edges)

    # Count total in/out lanes
    num_in_lanes = 0
    num_out_lanes = 0
    for edge in incoming_edges:
        num_in_lanes += edge["lanes"].count('+')
    for edge in outgoing_edges:
        num_out_lanes += edge["lanes"].count('+')
    for edge in bidirect_edges:
        if edge["inNode"] == node_id:
            num_in_lanes += edge["lanes"].count('-')
            num_out_lanes += edge["lanes"].count('+')
        else:
            num_in_lanes += edge["lanes"].count('+')
            num_out_lanes += edge["lanes"].count('-')

    # Classifier
    if num_in_edges == 1 and num_out_edges == 1 and num_bi_edges == 0:
        if num_in_lanes == num_out_lanes:
            return node_type.ROAD
        else:
            return node_type.LANE_ADJ
    elif num_in_edges == 0 and num_out_edges == 0 and num_bi_edges == 2:
        if bidirect_edges[0]["lanes"] == bidirect_edges[1]["lanes"]:
            return node_type.ROAD
        else:
            return node_type.LANE_ADJ
    elif num_in_edges + num_out_edges + num_bi_edges == 1:
        return node_type.END
    else:
        return node_type.JUNCTION



# Constants
RIGHT_HAND_DRIVE = False # If True, drivers sit on right side of car and drive on left side of road
MIN_TURN_ANGLE = 50 # Degrees. Apply chamfering if angle between two route edges is smaller than this
MIN_TURN_RADIUS = 5 # Chamfer size

# Pointers for progress tracking
idx_done = 1 # Nodes with seq < idx_done are done processing and locked forever
idx_next = 1 # Nodes with idx_done <= seq <= idx_next are inside the decision window

detailed_route = [] # list of generated routing points
lane_choice = 0 # 0 means legal lane farthest from curb, 
                # +1 means move one lane towards curb, 
                # Start with 0 because it's always a valid lane

# Helper to calculate the closer difference in two heading angles
# end - start, in Radians
def heading_diff(start:float, end:float):
    diff = end - start
    diff = (diff + math.pi) % (2 * math.pi) - math.pi
    return diff

# Helper to find node coordinates by nodeId
def get_node_coords(node_id:str) -> tuple[float, float, float]:
    for n in map_nodes:
        if n["id"] == node_id:
            return n["x"], n["y"], n["z"]
    raise ValueError(f"Node {node_id} not found in map_nodes")

# Helper to find edge connecting two nodes by nodeId
def get_edge(node_id1:str, node_id2:str) -> dict:
    for edge in map_edges:
        if edge["inNode"] == node_id1 and edge["outNode"] == node_id2:
            return edge
        if edge["inNode"] == node_id2 and edge["outNode"] == node_id1:
            return edge
    raise KeyError(f"No edges found connecting {node_id1} and {node_id2}.")

# Helper to get node radius (default road half-width at node)
def get_node_radius(node_id:str) -> float:
    for n in map_nodes:
        if n["id"] == node_id:
            return n["radius"]
    raise ValueError(f"Node {node_id} not found in map_nodes")

working_route_len = len(coarse_route) - 1
while idx_done < working_route_len:
    # Find the next special node
    while get_node_type(coarse_route[idx_next]["nodeId"]) == node_type.ROAD:
        if idx_next < working_route_len - 1:
            idx_next += 1
        else:
            break
    # Index of the next special (non-ROAD) node is now idx_next
    # If the end of route is reached
    if idx_next >= working_route_len - 1:
        pass # deal with this later
    # Gather required info about the edge we're driving on
    special_node_id = coarse_route[idx_next]["nodeId"]
    prev_node_id = coarse_route[idx_next-1]["nodeId"]
    special_in, special_out, special_bi = get_node_connections(special_node_id)
    special_node_type = get_node_type(special_node_id)
    prev_edge = get_edge(prev_node_id, special_node_id)
    num_legal_lanes = prev_edge["lanes"].count('+') if prev_edge["inNode"] == prev_node_id\
                 else prev_edge["lanes"].count('-')
    # Calculate car heading angle before the junction
    # Format: +x = 0 deg, +y = 90 deg
    car_heading = math.atan2(coarse_route[idx_next]["y"] - coarse_route[idx_next-1]["y"],
                             coarse_route[idx_next]["x"] - coarse_route[idx_next-1]["x"])
    # Calculate car heading angle after the junction
    target_heading = math.atan2(coarse_route[idx_next+1]["y"] - coarse_route[idx_next]["y"],
                                coarse_route[idx_next+1]["x"] - coarse_route[idx_next]["x"])
    # Decide which lane to drive in by the special node type
    if special_node_type == node_type.JUNCTION:
        # Calculate all possible heading angles going out from the junction
        exit_headings = []  # list of (heading_angle, edge) tuples
        for edge in special_out:
            # outNode is the far end of this outgoing edge
            ex, ey, _ = get_node_coords(edge["outNode"])
            jx, jy, _ = get_node_coords(special_node_id)
            heading = math.atan2(ey - jy, ex - jx)
            exit_headings.append((heading, edge))
        for edge in special_bi:
            # Determine which end is the far end relative to the junction
            if edge["inNode"] == special_node_id:
                far_node = edge["outNode"]
            else:
                far_node = edge["inNode"]
            # Skip the edge that leads back to the node we came from
            if far_node == prev_node_id:
                continue
            ex, ey, _ = get_node_coords(far_node)
            jx, jy, _ = get_node_coords(special_node_id)
            heading = math.atan2(ey - jy, ex - jx)
            exit_headings.append((heading, edge))
        exit_headings.sort(key=lambda h: heading_diff(h[0], target_heading))
        # Determine which exit the car is going, counting from the left
        idx_target_heading = 0
        for i in range(len(exit_headings)):
            if abs(target_heading - exit_headings[i][0]) < 0.01:
                print(special_node_id, i)
                idx_target_heading = i
                break
        # Decide which lane to drive in
        if idx_target_heading == 0: # turn left
            if RIGHT_HAND_DRIVE:
                lane_choice = num_legal_lanes - 1
            else:
                lane_choice = 0
        elif idx_target_heading == len(exit_headings) - 1: # turn right
            if RIGHT_HAND_DRIVE:
                lane_choice = 0
            else:
                lane_choice = num_legal_lanes - 1
        else:
            if RIGHT_HAND_DRIVE:
                lane_choice = num_legal_lanes - round((idx_target_heading + 1) / len(exit_headings) * num_legal_lanes)
            else:
                lane_choice = round((idx_target_heading + 1) / len(exit_headings) * num_legal_lanes) - 1
    elif special_node_type == node_type.LANE_ADJ:
        # The navigation graph does not provide lane alignment info
        # (nodes are always at road center)
        # Here we let the next JUNCTION decide which new lane to pick
        pass
    elif special_node_type == node_type.END:
        # Dead end, stick to curb to make U-turn easier
        lane_choice = num_legal_lanes - 1
    elif special_node_type == node_type.ROAD:
        # End of route, stick to curb
        lane_choice = num_legal_lanes - 1
    else:
        raise KeyError(f"Invalid node_type {special_node_type}")

    # Assign lane offset to each node in the decision window
    for i in range(idx_done, idx_next+1):
        final_node_coords = np.array([coarse_route[i]['x'], 
                               coarse_route[i]['y'], 
                               coarse_route[i]['z']])
        prev_node_coords = np.array([coarse_route[i-1]['x'], 
                              coarse_route[i-1]['y'], 
                              coarse_route[i-1]['z']])
        next_node_coords = np.array([coarse_route[i+1]['x'], 
                              coarse_route[i+1]['y'], 
                              coarse_route[i+1]['z']])
        in_edge = get_edge(coarse_route[i]["nodeId"], coarse_route[i-1]["nodeId"])
        out_edge = get_edge(coarse_route[i]["nodeId"], coarse_route[i+1]["nodeId"])
        # find normal vector in xy plane (assuming we're not flying...)
        tangent_xy = next_node_coords[0:2] - prev_node_coords[0:2]
        normal_xy = np.array([tangent_xy[1], -tangent_xy[0]])
        normal_xy /= np.sqrt(normal_xy[0]**2 + normal_xy[1]**2) # normalize
        # calculate lane offset (drive-side agnostic)
        lane_count = len(in_edge["lanes"])
        # road half-width at this node (prefer the edge end that IS this node)
        if in_edge["outNode"] == coarse_route[i]["nodeId"]:
            road_width = in_edge["outRadius"]
        elif isinstance(in_edge["inRadius"], float):
            road_width = in_edge["inRadius"]
        else:
            road_width = get_node_radius(coarse_route[i]["nodeId"])
        lane_width = (road_width * 2) / lane_count
        # Orient the lanes string to OUR travel direction (prev -> current).
        # lanes is stored in the edge's canonical inNode->outNode frame; index 0 is the
        # leftmost lane and the index grows toward the geometric-RIGHT of travel. When we
        # traverse outNode->inNode we must FLIP (reverse the order AND swap +/-): reversing
        # re-indexes so index 0 is leftmost of OUR travel, and swapping makes '+' again mean
        # "legal for OUR travel". A plain [::-1] (reverse without swap) leaves '+' pointing
        # at the ONCOMING lanes on against-canonical edges -> the offset lands on the wrong
        # side of the road. Then the legal ('+') lanes are a contiguous block and their
        # STRING INDEX (not a count) gives the true lane-center position across the road.
        if in_edge["inNode"] == coarse_route[i-1]["nodeId"]:
            oriented = in_edge["lanes"]
        else:
            oriented = ''.join(('+' if ch == '-' else '-' if ch == '+' else ch)
                               for ch in in_edge["lanes"][::-1])
        legal_idx = [k for k, ch in enumerate(oriented) if ch == '+']
        if not legal_idx:                 # degenerate (no '+'): fall back to all lanes
            legal_idx = list(range(lane_count))
        # lane_choice counts from the FAR curb inward; which side is the curb flips with the
        # drive side. RIGHT_HAND_DRIVE=True -> drive on the LEFT -> curb is the low (left) side.
        if RIGHT_HAND_DRIVE:
            g = legal_idx[len(legal_idx) - 1 - min(lane_choice, len(legal_idx) - 1)]
        else:
            g = legal_idx[min(lane_choice, len(legal_idx) - 1)]
        # lane center offset from the centerline along the geometric-right normal
        lane_offset = lane_width * (g - (lane_count - 1) / 2.0)
        final_node_coords[0:2] += normal_xy * lane_offset

        detailed_route.append(final_node_coords)
    idx_next += 1
    idx_done = idx_next

# Post-processing: chamfer sharp edges
def chamfer():
    chamfer_count = 0
    i = 1
    while i < len(detailed_route)-1:
        in_heading = math.atan2(detailed_route[i][1] - detailed_route[i-1][1],
                                detailed_route[i][0] - detailed_route[i-1][0])
        out_heading = math.atan2(detailed_route[i+1][1] - detailed_route[i][1],
                                detailed_route[i+1][0] - detailed_route[i][0])
        if abs(heading_diff(in_heading, out_heading)) > MIN_TURN_ANGLE / 180 * math.pi:
            chamfer_count += 1
            chamfer_size = min(np.linalg.norm(detailed_route[i+1] - detailed_route[i]),
                               np.linalg.norm(detailed_route[i-1] - detailed_route[i])) / 2
            chamfer_size = min(chamfer_size, MIN_TURN_RADIUS)
            intersection = detailed_route.pop(i)
            detailed_route.insert(i, intersection - chamfer_size *
                                np.array([np.cos(in_heading), np.sin(in_heading),0]))
            detailed_route.insert(i+1, intersection + chamfer_size *
                                np.array([np.cos(out_heading), np.sin(out_heading),0]))
            i += 1
        i += 1
    return chamfer_count
c = chamfer()
count = 0
print(c)
while c > 0:
    c = chamfer()
    print(c)
    count += 1
    if count >= 10:
        break

# Prepend the TRUE start point (raw first route point = the car / routePlanner origin),
# mirroring routeBuilder.lua. It was dropped by matching (interpolated, off-graph), which
# would otherwise make the route start ~27 m ahead of the car; the look-ahead selector then
# measures from the nearest route point (progress~0) and skips the first waypoint. Prepending
# the exact car position makes route[0] = the car so the first leg runs car -> first lane node.
# Not chamfered/offset: it is the exact start, not a road vertex.
if detailed_route:
    _first = detailed_route[0]
    _ds = ((_first[0] - float(raw_route[0]["x"])) ** 2
           + (_first[1] - float(raw_route[0]["y"])) ** 2
           + (_first[2] - float(raw_route[0]["z"])) ** 2)
    if _ds >= 0.01:
        detailed_route.insert(0, np.array([float(raw_route[0]["x"]),
                                           float(raw_route[0]["y"]),
                                           float(raw_route[0]["z"])]))

# Append the true final destination (raw last route point), mirroring routeBuilder.lua.
# It was dropped by matching (interpolated, off-graph); appending guarantees the route
# ends AT the destination. Not chamfered/offset: it is the exact goal, not a road vertex.
if detailed_route:
    _last = detailed_route[-1]
    _dd = ((_last[0] - float(raw_destination["x"])) ** 2
           + (_last[1] - float(raw_destination["y"])) ** 2
           + (_last[2] - float(raw_destination["z"])) ** 2)
    if _dd >= 0.01:
        detailed_route.append(np.array([float(raw_destination["x"]),
                                        float(raw_destination["y"]),
                                        float(raw_destination["z"])]))


# Save detailed route to file
with open('detailed_route.csv', 'w', newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['x', 'y', 'z'])
    for node in detailed_route:
        writer.writerow([round(node[0],3), round(node[1],3), round(node[2],3)])


# Export the route + node-matching diagnostics (mirrors routeBuilder.lua exportRoute).
# One row per RAW route point: seq,x,y,z,nearestNode,matchDist,kept,linkToPrevKept.
# linkToPrevKept: LINK = this kept node is directly connected to the previous kept node
# (path continuity); NOEDGE = not connected (graph gap / authoring bug); FIRST = first.
def export_route_csv(outpath="current_route.csv"):
    with open(outpath, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["seq", "x", "y", "z", "nearestNode", "matchDist", "kept", "linkToPrevKept"])
        prev_kept = None
        for i, p in enumerate(raw_route, start=1):
            nid, dist, kept = match_diag[i - 1]
            link = ""
            if kept:
                link = "FIRST" if prev_kept is None else ("LINK" if (prev_kept, nid) in _adj else "NOEDGE")
                prev_kept = nid
            w.writerow([i, round(p["x"], 3), round(p["y"], 3), round(p.get("z", 0), 3),
                        nid, round(dist, 3), 1 if kept else 0, link])
export_route_csv("route_out.csv")
