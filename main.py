import os
from obj.Route import Route
from obj.Instance import HVRPTWInstance
from algo.check_feasibility import check_solution_feasibility
from algo.LBBD import LBBD
import time


# 获取文件夹下所有文件和文件夹的名字
instance_files = []
for folder_path in ['HVRPTW Instances/25 customers',
                    'HVRPTW Instances/50 customers',
                    'HVRPTW Instances/100 customers']:
    files_and_dirs = os.listdir(folder_path)
    # 过滤出所有文件
    txt_files = [folder_path + '/' + file for file in files_and_dirs if
                 os.path.isfile(os.path.join(folder_path, file))]
    instance_files.extend(txt_files)

for file_name in instance_files:
    start_time = time.time()
    instance = HVRPTWInstance(file_name)
    print(instance.instance_name)
    Route.depot = instance.customers[0]
    LB_model = LBBD(instance, use_heuristic=False, use_UCF=True, use_VI=True, use_LNS=True)
    cost, routes = LB_model.solve(use_bac=True, time_limit=300, print_master_log=True, print_sub_log=False)
    if cost > 0:    # 找到了可行解
        print('*' * 100)
        print('*' * 100)
        print("Feasiblility:", check_solution_feasibility(routes, instance.customers[1:]))
        total_cost = 0.0
        for route in routes:
            # print(route)
            total_cost += route.get_total_cost()
        print("cost in model: ", cost, "recomputed cost: ", total_cost)
        print(time.time() - start_time)
        print('*' * 100)
        print('*' * 100)
    else:
        print('*' * 100)
        print('*' * 100)
        print("未找到可行解")
        print('*' * 100)
        print('*' * 100)
    print()
