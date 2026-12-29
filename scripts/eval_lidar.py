import sys
import yaml
import matplotlib.pyplot as plt   
from mcap.reader import NonSeekingReader
from mcap_protobuf.decoder import DecoderFactory
import math


#rotate function
def rotate(x, y, theta):
    return x * math.cos(theta) - y * math.sin(theta), x * math.sin(theta) + y * math.cos(theta) 


# move a cone from lidar view to track view
#rotate by 90 degrees to line lidar up with car, then shift by distance of lidar to car reference
# then rotate by the car's yaw and shift by where the car is

def lidar_to_world(x, y, car_x, car_y, car_yaw):
    cx, cy = rotate(x, y, math.pi/2)
    cx = cx + 1.244
    wx, wy = rotate(cx, cy, car_yaw)
    return wx + car_x, wy + car_y

#return the car's true data at the ground truth time closest to time given
def nearest_pose(t):
    best = 0
    for i in range(len(gt_t)):
        if abs(gt_t[i]-t) < abs(gt_t[best] - t):
            best = i
    return gt_x[best], gt_y[best], gt_yaw[best]

# matching lidar detection to closest real cone on track
def nearest_real_cone(x, y):
    best = 0
    for i in range(len(real_cones)):
        if math.dist((x, y), real_cones[i]) < math.dist((x, y), real_cones[best]):
            best = i
    return best, math.dist((x, y), real_cones[best])

#remove duplicates (so data isn't wrong)
def remove_duplicates(lst):
    no_dupes = []
    for c in lst:
        is_dup = False
        for k in no_dupes:
            if math.dist(c, k) <=.1:
                is_dup = True
                break
        if not is_dup:
            no_dupes.append(c)

    return no_dupes






#load track data
track = yaml.safe_load(open(sys.argv[2]))


# get specific cones
left = track["cones_left"]
right = track["cones_right"]
orange = track["cones_orange"] + track["cones_orange_big"]
real_cones = left + right + orange
before = len(real_cones)
real_cones = remove_duplicates(real_cones)
print("removed", before - len(real_cones), "duplicate cone(s)")

#split x and y coordinates for left, right, and orange cones
left_x = [c[0] for c in left]
left_y = [c[1] for c in left]

right_x = [c[0] for c in right]
right_y = [c[1] for c in right]

orange_x = [c[0] for c in orange]
orange_y = [c[1] for c in orange]


# open mcap, decode messages from filtered cones into a python object for each spin of the lidar and get coordinates
with open(sys.argv[1], "rb") as f:
    reader = NonSeekingReader(f, decoder_factories=[DecoderFactory()])
    scans = []
    try:
        for schema, channel, message, decoded in reader.iter_decoded_messages(topics=["filtered_cones"], log_time_order=False):
            
            cones = [(cone.position.x, cone.position.y) for cone in decoded.cones]
            scans.append((message.log_time, cones))
    except Exception as e:
        print("stopped early:", type(e).__name__, e)

first_cones = scans[0][1]
first_x = [c[0] for c in first_cones]
first_y = [c[1] for c in first_cones]
print("scans:", len(scans))

#find where lidar is mounted relative to car reference point        
# with open(sys.argv[1], "rb") as f:
#     reader = NonSeekingReader(f, decoder_factories=[DecoderFactory()])
#     for schema, channel, message, decoded in reader.iter_decoded_messages(topics=["tf"], log_time_order=False):
#         if decoded.child_frame_id == "os_sensor":
#             print(decoded)
#             break

    
with open(sys.argv[1], "rb") as f:
    reader = NonSeekingReader(f, decoder_factories=[DecoderFactory()])
    #get timestamp and location of the car itself (truth) and how slam sees it
    gt_t = []
    gt_x = []
    gt_y = []
    gt_yaw = []
    slam_t = []
    slam_x = []
    slam_y = []
    try:
        for schema, channel, message, decoded in reader.iter_decoded_messages(topics=["SceneUpdate"], log_time_order=False):
            for entity in decoded.entities:
                if entity.id == "ground_truth_pose":
                    p = entity.cubes[0].pose.position
                    q = entity.cubes[0].pose.orientation
                    gt_t.append(message.log_time)
                    gt_x.append(p.x)
                    gt_y.append(p.y)
                    gt_yaw.append(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)))
                if entity.id == "vehicle_pose_map":
                    p = entity.cubes[0].pose.position
                    slam_t.append(message.log_time)
                    slam_x.append(p.x)
                    slam_y.append(p.y)


    except Exception as e:
        print("stopped early:", type(e).__name__, e)

# find scanned cones locations in the track's coordinates
world_x = []
world_y = []
for t, cones in scans:
    car_x, car_y, car_yaw = nearest_pose(t)
    for x, y in cones:
        wx, wy = lidar_to_world(x, y, car_x, car_y, car_yaw)
        world_x.append(wx)
        world_y.append(wy)


# sort each lidar detection into matching with track or fake and average matched ones' errors
MATCH_DIST = .5 #if lidar detects less than .5m away a cone it counts as a match

matched = 0
fake = 0
errors = []
found = set()
for wx, wy in zip(world_x, world_y):
    index, d = nearest_real_cone(wx, wy)
    if d < MATCH_DIST:
        matched +=1
        errors.append(d)
        found.add(index)

    else:
        fake +=1

print("detections:", len(world_x))
print("matched:", matched, "fake:", fake)
print("avg error (m):", sum(errors) / len(errors))


#  out of all cones the lidar was close enough to see how many did it find

MAX_RANGE = 20 #from lidarfilter.hpp its the furthest it can detect

in_range = set()
closest = [float("inf")] * len(real_cones)
for t, cones in scans:
    car_x, car_y, car_yaw = nearest_pose(t)
    # 0, 0 is the lidar itself, so placing lidar in world
    lidar_x, lidar_y = lidar_to_world(0, 0, car_x, car_y, car_yaw)
    for i in range(len(real_cones)):

        #closest lidar got to it in closest
        d = math.dist((lidar_x, lidar_y), real_cones[i])
        closest[i] = min(closest[i], d)

        # in range cones
        if d < MAX_RANGE:
            in_range.add(i)

# cones in range and found
found_in_range = found & in_range
print("real cones:", len(real_cones), "in range:", len(in_range), "found:", len(found_in_range))
print("recall:", len(found_in_range) / len(in_range))


# pring any missed cone and how close the lidar ever got to it
missed = in_range - found
for i in sorted(missed):
    print("missed cone", i, real_cones[i], "closest:", round(closest[i], 1), "m")



# out of every in range cone calculate recall in each distance band as defined below

bands = [("near (<5m)", 0, 5), ("mid (5-15m)", 5, 15), ("far (15-20m)", 15, 20)]
for name, lo, hi in bands:
    in_band = {i for i in in_range if lo<=closest[i]<hi}
    found_band = in_band & found

    if len(in_band) > 0:
        print(name, "cones:", len(in_band), "found:", len(found_band), "recall:", round(len(found_band) / len(in_band), 3))






#scatterplot of track.yaml file
plt.scatter(left_x, left_y, c="blue")
plt.scatter(right_x, right_y, c="gold")
plt.scatter(orange_x, orange_y, c="orange")

plt.axis("equal")
plt.savefig("track.png")


# scatterplot of lidar detected cones
plt.figure()
plt.scatter(first_x, first_y, c="red")
plt.axis("equal")
plt.savefig("first_scan.png")


#image of track + true car path + slam path

plt.figure()
plt.scatter(left_x, left_y, c="blue")
plt.scatter(right_x, right_y, c="gold")
plt.scatter(orange_x, orange_y, c="orange")
plt.plot(gt_x, gt_y, c="black", label = "truth")

#shift slam by true start since slam maps in its own world
start_x, start_y, start_yaw = track["starting_pose_front_wing"]
slam_x_world = [x + start_x for x in slam_x]
slam_y_world = [y + start_y for y in slam_y]
plt.plot(slam_x_world, slam_y_world, c="red", label ="SLAM")



plt.axis("equal")
plt.legend()
plt.savefig("lap.png")


# track + lidar detcetions in the tracks coordinates
plt.figure()
plt.scatter(left_x, left_y, c="blue")
plt.scatter(right_x, right_y, c="gold")
plt.scatter(orange_x, orange_y, c="orange")
plt.scatter(world_x, world_y, c="red", s=2)
plt.axis("equal")
plt.savefig("detections.png")















