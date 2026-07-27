import nudged
from math import pi

# rmf_coordinates = [[25.0703, -27.4870], [25.0575, -22.1829],[29.2423, -14.9582],[21.6105, -17.7311]]
# robot_coordinates = [[-1.31, 1.01], [-2.49, -4.15], [-7.87, -10.38], [0.06, -9.19]]

# rmf_coordinates = [[68.54, -95.42],[72.76, -90.84],[63.69, -83.92],  [59.73, -88.50]]
# robot_coordinates= [[-2.50, -2.18],[-0.08, 0.77],[-5.49, 5.17],[-7.91, 2.21]]

# rmf_coordinates = [[68.67, -95.54],
#           [72.50, -91.06],
#           [63.82, -83.69],  
#           [59.71, -88.45]]
# robot_coordinates = [[-13.81, 13.05],
#           [-10.95, 11.00],
#           [-6.63, 16.46],
#           [-9.53, 18.70]]

#L14
rmf_coordinates = [[69.98, -96.5],[42.13, -93.26],[111.3, -9.71],  [119.48, -34.33]]
robot_coordinates = [[-1.67, -2.85],[-16.46, -0.76],[23.19, 51.81],[94.42, -75.2]]

#L1
rmf_coordinates = [[73.52, -100.11],[57.47, -86.40],[90.13, -71.56],  [59.71, -88.45]]
robot_coordinates = [[-16.49, 10.26],[-8.37, 20.28],[0.77, 0.14],[-1.3, -2.47]]

transforms = { 
    'rmf_to_robot': nudged.estimate(rmf_coordinates, robot_coordinates),
    'robot_to_rmf': nudged.estimate(robot_coordinates, rmf_coordinates)}

# transforms['orientation_offset'] = \
#         transforms['rmf_to_robot'].get_rotation()
#     mse = nudged.estimate_error(transforms['rmf_to_robot'],
#                                 rmf_coordinates,
#                                 robot_coordinates)
#     print(f"Coordinate transformation error: {mse}")
print ("error: " + str(nudged.estimate_error(transforms['rmf_to_robot'], rmf_coordinates,robot_coordinates )))
    

print("RMF to Robot transform:")
print(f"    rotation: {transforms['rmf_to_robot'].get_rotation()}")
print(f"    scale: {transforms['rmf_to_robot'].get_scale()}")
print(f"    trans: {transforms['rmf_to_robot'].get_translation()}")
print(f"    matrix: {transforms['rmf_to_robot'].get_matrix()}")

print("Robot to RMF transform:")
print(f"    rotation: {transforms['robot_to_rmf'].get_rotation()}")
print(f"    scale: {transforms['robot_to_rmf'].get_scale()}")
print(f"    trans: {transforms['robot_to_rmf'].get_translation()}")

print("----- Translate RMF to robot: ----")
print(f"    point flash_start : {transforms['rmf_to_robot'].transform([8.902293945469031,-15.603366005191761])}")
print(f"    point flash_1 : {transforms['rmf_to_robot'].transform([9.783123584017561,-15.593966249193388])}")
print(f"    point flash_2 : {transforms['rmf_to_robot'].transform([13.04453364597554,-15.630318756153267])}")
print(f"    point flash_3 : {transforms['rmf_to_robot'].transform([17.35454436355721,-15.630318756153267])}")
print(f"    point flash_4 : {transforms['rmf_to_robot'].transform([17.37511189461184,-19.509785034237044])}")
print(f"    point flash_5 : {transforms['rmf_to_robot'].transform([17.429068274781123,-21.60506569168774])}")
print(f"    point flash_end : {transforms['rmf_to_robot'].transform([22.985443391237787,-23.520415431204757])}")
print(f"    point flash_charger : {transforms['rmf_to_robot'].transform([23.80083088552159,-26.794748567715303])}")
print(f"    point flash_6 : {transforms['rmf_to_robot'].transform([23.016212010669538,-21.523240752124092])}")

print(f"    testing : {transforms['robot_to_rmf'].transform([-6.4572,2.3946])}")

#    vertices:
#     - - 8.902293945469031
#       - -15.603366005191761
#       - {is_charger: false, name: flash_start}
#     - - 9.783123584017561
#       - -15.593966249193388
#       - {name: flash_1}
#     - - 13.04453364597554
#       - -15.630318756153267
#       - {name: flash_2}
#     - - 17.35454436355721
#       - -15.630318756153267
#       - {name: flash_3}
#     - - 17.37511189461184
#       - -19.509785034237044
#       - {is_charger: false, name: flash_4}
#     - - 17.429068274781123
#       - -21.60506569168774
#       - {name: flash_5}
#     - - 22.985443391237787
#       - -23.520415431204757
#       - {is_charger: false, is_parking_spot: false, name: flash_end}
#     - - 23.80083088552159
#       - -26.794748567715303
#       - {is_charger: true, name: flash_charger}
#     - - 23.016212010669538
#       - -21.523240752124092
#       - {name: flash_6}