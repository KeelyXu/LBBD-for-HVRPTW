from obj.Instance import HVRPTWInstance
from obj.Route import Route


class HFVRPTWHeuristic:
    def __init__(self, instance):
        self.instance = instance

    def combined_heuristic(self):
        individual = []
        vehicle_paths = {vehicle_type: [] for vehicle_type in range(1, self.num_vehicles + 1)}
        # 优先考虑需求的客户
        remaining_customers = sorted(self.customers, key=lambda c: (c.time_window[1] - c.time_window[0], c.time_window[1]), reverse=True)

        # 遍历每种类型的车
        for vehicle_type in range(1, self.num_vehicles + 1):
            vehicle_capacity = self.vehicles[vehicle_type - 1].capacity
            num_vehicles_of_type = self.vehicles[vehicle_type - 1].vehicle_num  # 当前类型车辆的数量
            vehicle_type_index = 0  # 针对每种类型车的车辆索引，从0开始，用于该类型车内部编号

            # 对每种类型的每一辆车进行处理
            for _ in range(num_vehicles_of_type):
                remaining_capacity = vehicle_capacity  # 每辆车的剩余容量
                current_time = 0  # 车辆的当前时间，假设车辆一开始就处于可服务状态
                last_customer_index = None  # 上一个客户的编号，用于计算行驶时间
                vehicle_route = []
                # 先基于需求分配客户
                for customer in remaining_customers[:]:
                    if customer.demand <= remaining_capacity and customer.no!= 0:
                        # 分配客户到该车辆，这里使用vehicle_type_index + 1作为该类型车内部的车辆编号
                        vehicle_route.append(customer.no)
                        individual.append((customer.no, vehicle_type, vehicle_type_index + 1))
                        remaining_capacity -= customer.demand
                        remaining_customers.remove(customer)

                # 基于时间窗调整
                for customer in individual[:]:
                    # 查找已分配的客户并进行时间窗调整
                    customer_obj = self.customers[customer[0] - 1]  # 获取客户对象
                    if last_customer_index is None:
                        travel_time = 0  # 第一个客户没有行驶时间
                    else:
                        # 从上一个客户到当前客户的行驶时间
                        travel_time = self.time_matrix[last_customer_index][customer_obj.no]

                    # 计算服务开始时间
                    service_start_time = max(current_time + travel_time, customer_obj.time_window[0])  # 不能早于客户的最早时间
                    service_end_time = service_start_time + customer_obj.service_time  # 服务结束时间

                    # 检查是否满足时间窗口和容量约束
                    if service_end_time <= customer_obj.time_window[1]:
                        # 继续更新车辆的服务状态
                        current_time = service_end_time  # 更新当前时间为服务结束时间
                        last_customer_index = customer_obj.no  # 更新最后一个客户的编号
                    else:
                        continue  # 如果时间窗冲突，则跳过该客户
                # 更新车辆路径
                if vehicle_route:
                    vehicle_paths[vehicle_type].append(vehicle_route)

                vehicle_type_index += 1  # 针对该类型车，移动到下一辆车
                if not remaining_customers:  # 如果所有客户都已分配，跳出
                    break
        return individual,vehicle_paths

    def fitness(self, individual):
        total_cost = 0
        vehicle_used = {}  # 使用字典存储每种车辆类型的使用情况
        vehicle_last_customer = {}  # 使用字典存储每种车辆类型的最后服务客户记录

        for vehicle_type, vehicle in enumerate(self.vehicles, start=1):
            if vehicle.vehicle_num > 0:
                # 初始化该车辆类型的使用状态和最后服务客户
                vehicle_used[vehicle_type] = [0] * vehicle.vehicle_num  # 每辆车初始化为未使用状态
                vehicle_last_customer[vehicle_type] = [-1] * vehicle.vehicle_num  # 每辆车初始化为未服务

        for customer_id, vehicle_type, local_vehicle_num in individual:
            # 跳过配送中心（编号为0），不计算其成本
            if customer_id == 0:
                continue

            # 获取车辆类型对象和检查车辆编号是否合法
            if vehicle_type < 1 or vehicle_type > len(self.vehicles):
                raise ValueError("车辆类型编号超出合法范围")
            vehicle = self.vehicles[vehicle_type - 1]
            if local_vehicle_num < 1 or local_vehicle_num > vehicle.vehicle_num:
                raise ValueError("车辆编号超出对应车辆类型的合法范围")

            customer = self.customers[customer_id - 1]

            # 获取该车辆的最后服务客户编号
            last_customer_id = vehicle_last_customer[vehicle_type][local_vehicle_num - 1]

            # 如果是第一次服务客户，从配送中心到客户
            if last_customer_id == -1:
                cost = self.cost_matrix[0][customer_id]  # 配送中心到当前客户的运输成本
            else:
                # 如果车辆已经服务过其他客户，计算从上一个客户到当前客户的运输成本
                cost = self.cost_matrix[last_customer_id][customer_id]

            total_cost += cost  # 累加运输成本

            # 如果这是第一次使用该车辆，添加固定成本
            if vehicle_used[vehicle_type][local_vehicle_num - 1] == 0:
                total_cost += vehicle.fixed_cost  # 添加车辆固定成本
                vehicle_used[vehicle_type][local_vehicle_num - 1] = 1  # 标记车辆为已使用

            # 更新该车辆的最后服务客户编号
            vehicle_last_customer[vehicle_type][local_vehicle_num - 1] = customer_id

        for vehicle_type, last_customers in vehicle_last_customer.items():
            for local_vehicle_num, last_customer_id in enumerate(last_customers):
                if last_customer_id != -1:    # 如果车辆曾经服务过客户
                    return_cost = self.cost_matrix[last_customer_id][0]    # 从最后一个客户到配送中心的成本
                    total_cost += return_cost

        # 返回总成本，即适应度
        return total_cost


    def run(self):
        instance = self.instance
        instance_name = instance.instance_name

        self.instance = instance
        self.instance.cost_matrix = self.instance.vehicles[0].cost_matrix
        self.instance.time_matrix = self.instance.vehicles[0].time_matrix
        self.instance_name = instance_name
        self.customers = self.instance.customers[:]
        self.vehicles = self.instance.vehicles[:]
        self.cost_matrix = self.instance.cost_matrix
        self.time_matrix = self.instance.time_matrix
        self.num_vehicles = self.instance.vehicle_type_num
        self.n_customers = self.instance.cus_num

        initial_solution, vehicle_paths = self.combined_heuristic()
        initial_fitness = self.fitness(initial_solution)

        print(vehicle_paths)

        # 根据初始解构造路径
        routes = []
        for vehicle_type_id in vehicle_paths:
            i = 1
            route_lists = vehicle_paths[vehicle_type_id]
            for route_list in route_lists:
                route = Route(self.vehicles[vehicle_type_id - 1], i, [self.customers[cus_no] for cus_no in route_list])
                routes.append(route)
                i += 1


        # print(initial_solution)
        # print(vehicle_paths)
        # print(initial_fitness)

        return initial_fitness, routes


if __name__ == "__main__":
    instance_path = r'../../HVRPTW Instances/25 customers/R101.25A.txt'
    instance = HVRPTWInstance(instance_path)
    heuristic = HFVRPTWHeuristic(instance)
    Route.depot = heuristic.instance.customers[0]
    cost, routes = heuristic.run()

    print(cost)
    total_cost = 0
    for route in routes:
        print([cus.no for cus in route.customers])
        total_cost += route.get_total_cost()
        print("Load Feasibility: ", route.check_load_feasibility())
        print("TW Feasibility: ", route.check_tw_feasibility())
        for i in range(len(route.customers)):
            print(route.customers[i])
            print(route.service_start_time[i])
    print(total_cost)
