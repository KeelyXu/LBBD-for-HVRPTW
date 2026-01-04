from gurobipy import quicksum, Model, GRB

from obj.Instance import HVRPTWInstance
from obj.Route import Route


class HVRPTW_Model:

    def __init__(self):
        self.vehicles = None
        self.edges = None
        self.customers = None
        self.y = None
        self.x = None

    def construct_routes_from_solution(self):
        # 根据解的结果构建相应的路径
        # print("construct routes from solution")
        # for key in self.x:
        #     if self.x[key] > 0.5:
        #         print(key[0].type_id, key[1], key[2], key[3], " = ", self.x[key])

        # print("x: ")
        # for v, vk, i, j in self.x:
        #     if self.x[v, vk, i, j] > 0.5:
        #         print(f"x[{v.type_id},{vk},{i},{j}] = {self.x[v, vk, i, j]}")
        # print("y: ")
        # for v, vk, i in self.y:
        #     if self.y[v, vk, i] > 0.5:
        #         print(f"y[{v.type_id},{vk},{i}] = {self.y[v, vk, i]}")
        routes = []
        for v in self.vehicles:
            for vk in range(1, v.vehicle_num + 1):
                if self.y[v, vk, 0] < 0.5:
                    routes.append(Route(v, vk))
                    continue
                # print("最终使用", v.type_id, vk)
                # for cus in self.customers:
                #     if self.y[v, vk, cus.no] > 0.5:
                #         print(f"顾客{cus.no}在该车上")
                # 当前车辆被启用
                links = dict()
                for i, j in self.edges:
                    if (v, vk, i, j) in self.x and self.x[v, vk, i, j] > 0.5:
                        links[i] = j
                # 拼接路径
                cus_in_route = []
                current_cus_no = 0
                next_cus_no = links[current_cus_no]
                while next_cus_no != 0:
                    current_cus_no = next_cus_no
                    cus_in_route.append(self.customers[current_cus_no])
                    next_cus_no = links[current_cus_no]
                route = Route(v, vk, cus_in_route)
                routes.append(route)
        return routes


class BaseModel(HVRPTW_Model):

    """基础模型"""

    def __init__(self, instance: HVRPTWInstance):
        super().__init__()
        model = Model("Original Model")
        vehicles = instance.vehicles
        cus_num = len(instance.customers)
        customers = instance.customers
        # 创建辅助集合
        edges = [(i, j) for i in range(cus_num) for j in range(cus_num) if i != j]
        demands = {cus.no: cus.demand for cus in instance.customers}
        C = list(range(1, cus_num))
        N = list(range(cus_num))
        # 创建决策变量
        w = {(v, vk, i): model.addVar(vtype='C', name=f"w^({v.type_id},{vk})_{i}",
                                      lb=customers[i].time_window[0], ub=customers[i].time_window[1])
             for v in vehicles for vk in range(1, v.vehicle_num + 1) for i in N}
        y = {(v, vk, i): model.addVar(vtype='B', name=f"y^({v.type_id},{vk})_{i}")
             for v in vehicles for vk in range(1, v.vehicle_num + 1) for i in N}
        x = {(v, vk, i, j): model.addVar(vtype='B', name=f"x^({v.type_id},{vk})_({i},{j})")
             for v in vehicles for vk in range(1, v.vehicle_num + 1) for i, j in edges}

        # 添加目标函数
        sum_fixed_cost = quicksum([v.fixed_cost * y[v, vk, 0] for v in vehicles for vk in range(1, v.vehicle_num + 1)])
        sum_variable_cost = quicksum([v.cost_matrix[i][j] * x[v, vk, i, j]
                                      for v in vehicles for vk in range(1, v.vehicle_num + 1) for i, j in edges])
        # (1): 最小化固定成本和可变成本
        model.setObjective(sum_fixed_cost + sum_variable_cost, GRB.MINIMIZE)

        # 添加约束条件
        # (2): 确保车辆不超载
        for v in vehicles:
            for vk in range(1, v.vehicle_num + 1):
                model.addConstr(quicksum([demands[i] * y[v, vk, i] for i in C]) <= v.capacity * y[v, vk, 0])
        # (3): 确保每个顾客点被服务且仅被服务一次
        for i in C:
            model.addConstr(quicksum([y[v, vk, i] for v in vehicles for vk in range(1, v.vehicle_num + 1)]) == 1)
        # (4): 确保各类车辆的使用数目不超过相应的车辆数
        for v in vehicles:
            model.addConstr(quicksum([y[v, vk, 0] for vk in range(1, v.vehicle_num + 1)]) <= v.vehicle_num)
        # (5): 保持变量一致性（如果vk服务了顾客j，vk一定有对j的入度，反之相反）
        for v in vehicles:
            for vk in range(1, v.vehicle_num + 1):
                for j in N:
                    model.addConstr(quicksum([x[v, vk, i, j] for i in N if i != j]) == y[v, vk, j])
        # (6): 保持变量一致性（如果vk服务了顾客i，vk一定有对i的出度，反之相反）
        for v in vehicles:
            for vk in range(1, v.vehicle_num + 1):
                for i in N:
                    model.addConstr(quicksum([x[v, vk, i, j] for j in N if i != j]) == y[v, vk, i])
        # (7): 在存在顺序访问的情况下，要保证时间窗的顺序（同时可以消除子回路）
        for v in vehicles:
            time_matrix = v.time_matrix
            for vk in range(1, v.vehicle_num + 1):
                for i, j in edges:
                    if j != 0:
                        M = max(customers[i].time_window[1] - customers[j].time_window[0] +
                                time_matrix[i][j] + customers[i].service_time, 0)
                        model.addConstr(w[v, vk, i] + customers[i].service_time + time_matrix[i][j]
                                        - M * (1 - x[v, vk, i, j]) <= w[v, vk, j])

        # 约束(8)(9)(10)已包含在变量定义中

        # 为防止出现对称解的结构，再增加相应约束
        for v in vehicles:
            for vk in range(1, v.vehicle_num):
                model.addConstr(y[v, vk, 0] >= y[v, vk+1, 0])

        self.model = model
        self.w = w
        self.y = y
        self.x = x
        self.vehicles = vehicles
        self.customers = customers
        self.edges = edges

    def solve(self, print_log=False, time_limit: float = 600.0):
        if not print_log:
            # 关闭日志输出
            self.model.setParam('OutputFlag', 0)
        self.model.setParam('TimeLimit', time_limit)
        self.model.optimize()

        # 检查求解状态
        if self.model.Status == GRB.OPTIMAL:
            print('Optimal solution found')
        elif self.model.Status == GRB.TIME_LIMIT:
            print('Time limit reached, solution may not be optimal')
        elif self.model.Status == GRB.INFEASIBLE:
            print('Model is infeasible')
        else:
            print('Other status:', self.model.Status)

        if self.model.SolCount > 0:
            for key in self.w:
                self.w[key] = self.w[key].x
            for key in self.x:
                self.x[key] = self.x[key].x
            for key in self.y:
                self.y[key] = self.y[key].x
            routes = self.construct_routes_from_solution()
            return self.model.ObjVal, routes
        print("No solution found yet")
        return -1, None


if __name__ == "__main__":
    # test
    import os
    from check_feasibility import check_solution_feasibility
    import time

    # 获取文件夹下所有文件和文件夹的名字
    instance_files = []
    for folder_path in ['HVRPTW Instances/25 customers', 'HVRPTW Instances/50 customers', 'HVRPTW Instances/100 customers']:
        files_and_dirs = os.listdir(folder_path)
        # 过滤出所有文件
        txt_files = [folder_path + '/' + file for file in files_and_dirs if
                     os.path.isfile(os.path.join(folder_path, file))]
        instance_files.extend(txt_files)

    for file_name in instance_files:
        start_time = time.time()
        instance = HVRPTWInstance(file_name)
        if instance.instance_name in ["R101.50A", "R101.50B", "R101.50C", "R201.50B", "R201.50C", "RC101.50A", "RC101.50B", "RC101.50C", "RC201.50A", "RC201.50B", "RC201.50C"]:
            print(instance.instance_name)
            Route.depot = instance.customers[0]
            model = BaseModel(instance)
            cost, routes = model.solve(time_limit=300, print_log=True)
            print(f"Time: {time.time() - start_time}s")
            if cost > 0:
                print("Feasible:", check_solution_feasibility(routes, instance.customers[1:]))
                total_cost = 0.0
                for route in routes:
                    print(route)
                    total_cost += route.get_total_cost()
                print("cost in model: ", cost, "recomputed cost: ", total_cost)
            print()
