import sys
import yaml
from mcap.reader import NonSeekingReader
from mcap_protobuf.decoder import DecoderFactory
import math


#rotate function
def rotate(x, y, theta):
    return x * math.cos(theta) - y * math.sin(theta), x * math.sin(theta) + y * math.cos(theta) 


#return the car's true data at the ground truth time closest to time given
def nearest_pose(t):
    best = 0
    for i in range(len(gt_t)):
        if abs(gt_t[i]-t) < abs(gt_t[best] - t):
            best = i
    return gt_x[best], gt_y[best], gt_yaw[best]

# matching a point to closest real cone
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



    
with open(sys.argv[1], "rb") as f:
    reader = NonSeekingReader(f, decoder_factories=[DecoderFactory()])
    #get timestamp and location of the car itself (truth)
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

if len(gt_t) == 0:
    sys.exit("no ground_truth_pose found in " + sys.argv[1] + " (this script needs a sim recording)")

if len(slam_t) == 0:
    sys.exit("no vehicle_pose_map found in " + sys.argv[1])


# slam map's 0,0 is where car started whereas sim track can start car at non 0,0 loc- so rotate by the start yaw and then shift by the start position
start_x, start_y, start_yaw = track["starting_pose_front_wing"]
slam_wx = []
slam_wy = []
for x, y in zip(slam_x, slam_y):
    rx, ry = rotate(x, y, start_yaw)
    slam_wx.append(rx + start_x)
    slam_wy.append(ry + start_y)



# drift: how far slam's guess of the car is from where the car really was
drift = []
for t, sx, sy in zip(slam_t, slam_wx, slam_wy):
    gx, gy, gyaw = nearest_pose(t)
    drift.append(math.dist((sx, sy), (gx, gy)))


print("slam poses:", len(drift))
print("avg drift (m):", sum(drift) / len(drift))
print("max drift (m):", max(drift))
print("final drift (m):", drift[-1])


