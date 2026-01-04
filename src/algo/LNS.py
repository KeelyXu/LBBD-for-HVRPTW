import math
import random
import time

from obj.Instance import HVRPTWInstance
from obj.Customer import Customer
from obj.Route import Route
from algo.ConflictGraph import ConflictGraph
from algo.BiDirectionalDP import reorder
from algo.LBBD import LBBD


def cal_proximity(last_cus: Customer, cus: Customer, remain_cus_pool: list[Customer],
                  cost_matrix: list[list[float]], time_matrix: list[list[float]]):
    c = cost_matrix[last_cus.no][cus.no]
    max_c = max([cost_matrix[last_cus.no][other_cus.no] for other_cus in
                 remain_cus_pool])
    t_ij = time_matrix[last_cus.no][cus.no] + last_cus.service_time
    t_ji = time_matrix[cus.no][last_cus.no] + cus.service_time
    T_ij = max(1, min(cus.time_window[1], last_cus.time_window[1] + t_ij) -
               max(cus.time_window[0], last_cus.time_window[0] + t_ij))
    T_ji = max(1, min(last_cus.time_window[1], cus.time_window[1] + t_ji) -
               max(last_cus.time_window[0], cus.time_window[0] + t_ji))
    proximity = 1 / (c / max_c + 1 / (T_ij + T_ji))
    return proximity


def split_at_cus_no(cus_list: list[int], cus_no: list[int]):
    pointer = 0
    for pointer in range(len(cus_list)):
        if cus_list[pointer] in cus_no:
            break
    first_list = cus_list[:pointer]

    for pointer in range(pointer + 1, len(cus_list)):
        if cus_list[pointer] not in cus_no:
            break
    second_list = cus_list[pointer:]
    return first_list, second_list


def remove_empty_partial_paths(partial_routes: dict):
    # 删除路径片段中的空路径
    for key in partial_routes:
        partial_route = partial_routes[key]
        reserve_route = []
        for route in partial_route:
            if len(route) == 0:
                continue
            reserve_route.append(route)
        partial_routes[key] = reserve_route
    return partial_routes


class LNS:

    """大规模邻域搜索，用于构造精确解的初始解"""

    def __init__(self, instance: HVRPTWInstance, conflict_graphs: ConflictGraph = None):
        self.instance = instance
        self.customers = instance.customers
        self.vehicles = instance.vehicles
        if conflict_graphs is None:
            self.conflict_graphs = ConflictGraph(instance)
        else:
            self.conflict_graphs = conflict_graphs
        tw_density = instance.tw_density
        tw_width = instance.tw_width
        cus_num = len(self.customers) - 1
        vehicle_num = sum([vehicle.vehicle_num for vehicle in self.vehicles])
        self.theta = - tw_density ** 2 + 0.9 * tw_density + 0.6
        self.remove_cus_num = max(2, math.ceil(4 * math.log(100 * tw_density / (cus_num + vehicle_num + tw_width))) + 9)
        self.time_limit = math.ceil(1295 * math.log(cus_num + vehicle_num) - 3400) / 100

    def constructive_heuristic(self, eta: float, psi1: float, psi2: float,
                               lamda: float, alpha1: float, alpha2: float, mu: float,
                               max_memory_len: int = 1,
                               use_dp_to_reorder=False):
        # 使用Solomon I1的改进版本构造初始解
        assert alpha1 + alpha2 == 1
        assert psi1 + psi2 == 1

        # 参数theta是与问题本身相关的
        theta = self.theta

        NI = self.customers[1:]
        routes = []
        phi_of_vehicle_dict = dict()
        # 将vehicle按容量升序排列
        vehicles = sorted(self.vehicles, key=lambda x: x.capacity)
        for vehicle in vehicles:
            # 先计算此类车的phi
            conflict_lists = self.conflict_graphs.conflict_lists_of_vehicle[vehicle.type_id]
            phi = {cus.no: len(conflict_lists[cus.no]) for cus in self.customers[1:]}
            phi_of_vehicle_dict[vehicle.type_id] = phi
            # 计算NI中每个顾客点的优先度并进行降序排序
            priorities = [(cus, (1 - eta) * phi[cus.no] - eta * cus.time_window[1]) for cus in NI]
            priorities.sort(key=lambda x: x[1], reverse=True)
            new_route_num = min(vehicle.vehicle_num, len(NI))
            del_cus = []
            # 初始化路径
            for vehicle_id in range(1, new_route_num + 1):
                # 选择优先度最高的可行的顾客点插入
                del_id = -1
                cus = None
                for i in range(len(priorities)):
                    cus = priorities[i][0]
                    # 检查时间窗和载重是否可行
                    if vehicle.capacity > cus.demand and Route(vehicle, vehicle_id, [cus]).check_tw_feasibility():
                        del_id = i
                        break
                del priorities[del_id]
                del_cus.append(cus)
                route = Route(vehicle, vehicle_id,
                              [cus],
                              cal_service_start_time=True, cal_total_load=True)
                routes.append(route)
            for vehicle_id in range(new_route_num + 1, vehicle.vehicle_num + 1):
                route = Route(vehicle, vehicle_id,
                              cal_service_start_time=True, cal_total_load=True)
                routes.append(route)
            # 更新NI
            for cus in del_cus:
                NI.remove(cus)

        pointer = 0
        reorder_routes = False
        while pointer < len(NI):
            cus = NI[pointer]
            can_be_inserted = False
            pos_and_cost = []
            for route_id in range(len(routes)):
                route = routes[route_id]
                # 检查载重是否可行
                if route.total_load + cus.demand > route.vehicle.capacity:
                    continue
                # 计算每个插入位置对应的插入代价
                for pos in range(len(route.customers) + 1):
                    if pos == 0:
                        front = route.depot
                        front_start_time = front.time_window[0]
                    else:
                        front = route.customers[pos - 1]
                        front_start_time = route.service_start_time[pos - 1]
                    if pos == len(route.customers):
                        after = route.depot
                    else:
                        after = route.customers[pos]
                    vehicle = route.vehicle
                    cost_matrix = vehicle.cost_matrix
                    time_matrix = vehicle.time_matrix
                    c_iu = cost_matrix[front.no][cus.no]
                    c_uj = cost_matrix[cus.no][after.no]
                    c_ij = cost_matrix[front.no][after.no]
                    service_start_time_of_u = max(front_start_time + front.service_time + time_matrix[front.no][cus.no], cus.time_window[0])
                    w_j_after_insertion = max(service_start_time_of_u + cus.service_time + time_matrix[cus.no][after.no], after.time_window[0])
                    # 检查时间窗是否可行
                    if service_start_time_of_u < cus.time_window[1] and w_j_after_insertion < after.time_window[1]:
                        if pos + 1 < len(route.customers):  # 还有从pos + 2开始的顾客的tw可行性需要检查
                            service_start_time_copy = route.service_start_time[:]
                            route.customers.insert(pos, cus)
                            route.service_start_time.insert(pos, service_start_time_of_u)
                            route.service_start_time[pos + 1] = w_j_after_insertion
                            is_feasible = route.update_service_start_time(from_id=pos + 2)
                            # 回退
                            route.service_start_time = service_start_time_copy
                            del route.customers[pos]
                            if not is_feasible:
                                continue
                    else:
                        continue
                    can_be_inserted = True
                    w_j_before_insertion = max(front_start_time + front.service_time + time_matrix[front.no][after.no], after.time_window[0])
                    c1 = alpha1 * (c_iu + c_uj - mu * c_ij) + alpha2 * (w_j_after_insertion - w_j_before_insertion)
                    c2 = lamda * cost_matrix[0][cus.no] - c1
                    c3 = psi1 * phi_of_vehicle_dict[route.vehicle_type][cus.no] - psi2 * c2
                    pos_and_cost.append((route_id, pos, c3))

            if can_be_inserted:
                # 寻找cost最小的路径和位置进行插入
                best_pos_and_cost = min(pos_and_cost, key=lambda x: x[2])
                best_route_id = best_pos_and_cost[0]
                best_pos = best_pos_and_cost[1]
                routes[best_route_id].insert_and_update(best_pos, cus)
                # 更新NI
                del NI[pointer]
            else:
                pointer += 1

            if not reorder_routes and pointer == len(NI) and pointer > 0 and use_dp_to_reorder:
                # 顾客点未被全部插入的补救方式1；对路径进行重新优化，以查看是否能出现可行的插入位置
                reorder_routes = True
                new_routes = []
                for route in routes:
                    new_route = reorder(route)
                    new_routes.append(new_route)
                routes = new_routes
                pointer = 0

        EP = NI
        former_route_of_cus = {cus.no: [] for cus in EP}    # 类似于禁忌表
        counter_of_insertion = dict()

        while len(EP) > 0:
            # 顾客点未被全部插入的补救方式2；插入违反约束最小的顾客点+移除其它顾客点以恢复可行性
            pos_and_inf = []
            for cus in EP:
                for route_id in range(len(routes)):
                    # cus不能被重新插入之前刚刚从中移除的路径（如有）
                    if route_id in former_route_of_cus[cus.no]:
                        continue
                    route = routes[route_id]
                    # 计算超载不可行度
                    inf2 = max(route.total_load + cus.demand - route.vehicle.capacity, 0)
                    # 计算插入的惩罚因子
                    if cus.no in counter_of_insertion:
                        penalty_factor = 100 * counter_of_insertion[cus.no]
                    else:
                        penalty_factor = 1
                    # 计算每个插入位置对应的时间窗不可行度
                    for pos in range(len(route.customers) + 1):
                        # 尝试将顾客插入
                        service_start_time_copy = route.service_start_time[:]
                        route.customers.insert(pos, cus)
                        route.service_start_time.insert(pos, 0.0)
                        route.update_service_start_time(from_id=pos)
                        inf1 = route.get_tw_infeasibility(pos)
                        actual_inf = ((1 - theta) * inf1 + theta * inf2)
                        inf = penalty_factor * ((1 - theta) * inf1 + theta * inf2)  # 加入惩罚因子以尽量避免cycle
                        # 回退
                        route.service_start_time = service_start_time_copy
                        del route.customers[pos]
                        pos_and_inf.append((cus, route_id, pos, inf, actual_inf))

            # 选择inf最小的顾客和对应的位置进行插入
            best_pos_and_inf = min(pos_and_inf, key=lambda x: x[3])
            best_cus = best_pos_and_inf[0]
            best_route_id = best_pos_and_inf[1]
            best_pos = best_pos_and_inf[2]
            best_inf = best_pos_and_inf[3]
            actual_inf = best_pos_and_inf[4]
            inserted_cus = best_cus
            routes[best_route_id].insert_and_update(best_pos, best_cus)
            # 如果还没有对应的counter，为其设置
            if best_cus.no not in counter_of_insertion:
                counter_of_insertion[best_cus.no] = 0
            # 同步更新本轮插入情况，以避免后续出现循环插入和移除的问题
            counter_of_insertion[best_cus.no] += 1
            EP.remove(best_cus)

            route = routes[best_route_id]
            if best_inf > 1e-5:     # 路线不可行
                pos_and_inf = []
                # 计算移除当前路径中除刚插入顾客点外其它顾客点（根据对于减少解的不可行度的贡献）
                for pos in range(len(route.customers)):
                    if route.customers[pos] == inserted_cus:
                        # 不能删除刚刚插入的顾客
                        continue
                    # 尝试将顾客删除
                    del_cus = route.customers[pos]
                    # 计算超载不可行度
                    inf2 = max(route.total_load - del_cus.demand - route.vehicle.capacity, 0)
                    service_start_time_copy = route.service_start_time[:]
                    del route.customers[pos]
                    route.service_start_time.pop()
                    route.update_service_start_time(from_id=pos)
                    inf1 = route.get_tw_infeasibility(0)
                    if del_cus.no in counter_of_insertion:
                        penalty_factor = 100 * counter_of_insertion[del_cus.no]
                    else:
                        penalty_factor = 1
                    inf = penalty_factor * ((1 - theta) * inf1 + theta * inf2)
                    # 回退
                    route.service_start_time = service_start_time_copy
                    route.customers.insert(pos, del_cus)
                    if (1 - theta) * inf1 + theta * inf2 < actual_inf:
                        pos_and_inf.append((pos, inf))

                random.shuffle(pos_and_inf)
                while True:
                    # 选择inf最小的顾客进行删除
                    best_pos_and_inf = min(pos_and_inf, key=lambda x: x[1])
                    best_pos = best_pos_and_inf[0]
                    best_cus = route.customers[best_pos]
                    # 移除顾客点并将其记录在former_route_of_cus中
                    if best_cus.no not in former_route_of_cus:
                        former_route_of_cus[best_cus.no] = []
                    former_route_of_cus[best_cus.no].append(best_route_id)
                    if len(former_route_of_cus[best_cus.no]) > max_memory_len:
                        former_route_of_cus[best_cus.no].pop(0)
                    route.delete_and_update(best_pos)
                    # 将移除的顾客点加入EP
                    EP.append(best_cus)
                    pos_and_inf.remove(best_pos_and_inf)
                    for i in range(len(pos_and_inf)):
                        if pos_and_inf[i][0] > best_pos:
                            pos_and_inf[i] = (pos_and_inf[i][0] - 1, pos_and_inf[i][1])
                    # 如果得到了可行解，退出循环
                    if route.check_load_feasibility() and route.check_tw_feasibility():
                        break

        return routes

    def proximity_operator(self, routes: list[Route], D: float):
        partial_routes = {route: [[0] + [cus.no for cus in route.customers] + [0]] for route in routes}
        # 选出地理位置和时间窗接近的指定个数的顾客点
        remove_cus_num = self.remove_cus_num
        remove_cus_pool = []
        remain_cus_pool = self.customers[1:]
        # 先随机选择一个seed customer
        chosen_cus = random.choice(remain_cus_pool)
        chosen_route = None
        for route in routes:
            if chosen_cus in route.customers:
                chosen_route = route
                break
        counter = 0
        # 对其它每个顾客，计算与seed顾客的proximity
        while True:
            for i in range(len(partial_routes[chosen_route])):
                partial_route = partial_routes[chosen_route][i]
                if chosen_cus.no in partial_route:
                    first_route, second_route = split_at_cus_no(partial_route, [chosen_cus.no])
                    partial_routes[chosen_route][i] = first_route
                    partial_routes[chosen_route].append(second_route)
                    break
            counter += 1
            remove_cus_pool.append(chosen_cus)
            remain_cus_pool.remove(chosen_cus)
            last_cus = chosen_cus
            if counter == remove_cus_num:
                break
            # 选取新一轮要移除的顾客点
            proximitys = []
            for route in routes:
                for cus in route.customers:
                    # 只考虑尚未被删除的顾客
                    if cus in remove_cus_pool:
                        continue
                    # 对不同的车辆下的proximity都要进行讨论
                    tmp_proximitys = []
                    for v in self.vehicles:
                        cost_matrix = v.cost_matrix
                        time_matrix = v.time_matrix
                        proximity = cal_proximity(last_cus, cus, remain_cus_pool,
                                                  cost_matrix, time_matrix)
                        tmp_proximitys.append(proximity)
                    # 选择proximity最大的作为最终proximity的衡量
                    proximitys.append((route, cus, max(tmp_proximitys)))
            # 对proximity按照降序排列
            proximitys.sort(key=lambda x: x[2], reverse=True)
            # 生成随机位次
            rank = math.ceil(len(proximitys) * random.random() ** D) - 1
            # 删除顾客并进行相应处理
            chosen_route = proximitys[rank][0]
            chosen_cus = proximitys[rank][1]

        partial_routes = remove_empty_partial_paths(partial_routes)

        return partial_routes, remove_cus_pool

    def route_portion_operator(self, routes: list[Route], D: float, f_rp: float = 1.0):
        partial_routes = {route: [[0] + [cus.no for cus in route.customers] + [0]] for route in routes}
        # 在移除顾客点时，不仅移除单个顾客点，还会移除周围顾客点，让路径中有更多可插入的余地
        remove_cus_num = self.remove_cus_num
        remove_cus_pool = []
        remain_cus_pool = self.customers[1:]
        non_empty_routes_with_no_pivot = [rt for rt in routes if len(rt.customers) > 0]
        # 随机选择first pivot
        while True:
            random_route = random.choice(routes)
            if len(random_route.customers) > 0:
                first_pivot_id_in_route = random.randint(0, len(random_route.customers) - 1)
                first_pivot = random_route.customers[first_pivot_id_in_route]
                break
        # 计算移除邻域的最大半径
        front = random_route.customers[first_pivot_id_in_route - 1] if first_pivot_id_in_route > 0 else random_route.depot
        after = random_route.customers[first_pivot_id_in_route + 1] if first_pivot_id_in_route + 1 < len(random_route.customers) else random_route.depot
        cost_matrix = random_route.vehicle.cost_matrix
        max_d = f_rp * max(cost_matrix[front.no][first_pivot.no], cost_matrix[first_pivot.no][after.no])
        # 移除该顾客
        chosen_route = random_route
        new_pivot = first_pivot
        counter = 0
        while True:
            cost_matrix = chosen_route.vehicle.cost_matrix
            time_matrix = chosen_route.vehicle.time_matrix
            # 在顾客所在的路径片段内删除顾客及最大半径内的顾客
            for i in range(len(partial_routes[chosen_route])):
                partial_route = partial_routes[chosen_route][i]
                if new_pivot.no in partial_route:
                    # 找到了顾客所在的路径片段
                    chosen_cus_pos = partial_route.index(new_pivot.no)
                    left = chosen_cus_pos - 1
                    right = chosen_cus_pos + 1
                    del_cus = [new_pivot.no]
                    while left >= 0:
                        cus_no = partial_route[left]
                        if cus_no == 0:
                            break
                        # proximity is calculated along the route
                        proximity = cal_proximity(new_pivot, self.customers[cus_no],
                                                  [self.customers[no] for no in partial_route if no != 0], cost_matrix, time_matrix)
                        if proximity > max_d:
                            del_cus.append(cus_no)
                            break
                        del_cus.append(cus_no)
                        left -= 1
                    while right < len(partial_route):
                        cus_no = partial_route[right]
                        if cus_no == 0:
                            break
                        # proximity is calculated along the route
                        proximity = cal_proximity(new_pivot, self.customers[cus_no],
                                                  [self.customers[no] for no in partial_route if no != 0], cost_matrix, time_matrix)
                        if proximity > max_d:
                            del_cus.append(cus_no)
                            break
                        del_cus.append(cus_no)
                        right += 1
                    # 从partial_route中删除del_cus中的顾客
                    del_num = min(remove_cus_num - counter, len(partial_route))
                    del_cus = del_cus[:del_num]
                    first_route, second_route = split_at_cus_no(partial_route, del_cus)
                    partial_routes[chosen_route][i] = first_route
                    partial_routes[chosen_route].append(second_route)
                    counter += 1
                    remove_cus_pool.extend([self.customers[cus_no] for cus_no in del_cus])
                    for cus_no in del_cus:
                        remain_cus_pool.remove(self.customers[cus_no])
                    non_empty_routes_with_no_pivot.remove(chosen_route)
                    break

            if counter == remove_cus_num or len(non_empty_routes_with_no_pivot) == 0:
                break

            proximitys = []
            # 根据proximity选择下一个pivot
            for route in non_empty_routes_with_no_pivot:
                for i in range(len(route.customers)):
                    cus = route.customers[i]
                    # 对不同的车辆下的proximity都要进行讨论
                    tmp_proximitys = []
                    for v in self.vehicles:
                        cost_matrix = v.cost_matrix
                        time_matrix = v.time_matrix
                        proximity = cal_proximity(first_pivot, cus, remain_cus_pool, cost_matrix, time_matrix)
                        tmp_proximitys.append(proximity)
                    # 选择proximity最大的作为最终proximity的衡量
                    proximitys.append((route, i, max(tmp_proximitys)))
            # 对proximity按照降序排列
            proximitys.sort(key=lambda x: x[2], reverse=True)
            # 生成随机位次
            rank = math.ceil(len(proximitys) * random.random() ** D) - 1
            chosen_route = proximitys[rank][0]
            chosen_cus_pos = proximitys[rank][1]
            new_pivot = chosen_route.customers[chosen_cus_pos]

        partial_routes = remove_empty_partial_paths(partial_routes)

        return partial_routes, remove_cus_pool

    def longest_detour_operator(self, routes: list[Route], D: float):
        partial_routes = {route: [[0] + [cus.no for cus in route.customers] + [0]] for route in routes}
        # 移除那些移除后能使得cost saving最大的顾客点
        remove_cus_num = self.remove_cus_num
        remove_cus_pool = []
        # 计算每个顾客点的cost saving，注意，每次迭代中这个list的变化很小，应避免重复计算
        saving_of_route_and_pos = []
        for route in routes:
            cost_matrix = route.vehicle.cost_matrix
            for i in range(len(route.customers)):
                cus = route.customers[i]
                if i == 0:
                    front = route.depot
                else:
                    front = route.customers[i - 1]
                if i == len(route.customers) - 1:
                    after = route.depot
                else:
                    after = route.customers[i + 1]
                cost_saving = cost_matrix[front.no][cus.no] + cost_matrix[cus.no][after.no] - \
                              cost_matrix[front.no][after.no]
                saving_of_route_and_pos.append((route, cus, cost_saving))

        for it in range(remove_cus_num):
            # 每一轮迭代，删除一个顾客点
            # 对cost saving按照降序排列
            saving_of_route_and_pos.sort(key=lambda x: x[2], reverse=True)
            # 生成随机位次
            rank = math.ceil(len(saving_of_route_and_pos) * random.random() ** D) - 1
            # 删除顾客并进行相应处理
            chosen_route = saving_of_route_and_pos[rank][0]
            chosen_cus = saving_of_route_and_pos[rank][1]
            first_route = []
            second_route = []
            for i in range(len(partial_routes[chosen_route])):
                partial_route = partial_routes[chosen_route][i]
                if chosen_cus.no in partial_route:
                    # 找到要删除的顾客点所在的路径片段
                    first_route, second_route = split_at_cus_no(partial_route, [chosen_cus.no])
                    partial_routes[chosen_route][i] = first_route
                    partial_routes[chosen_route].append(second_route)
                    remove_cus_pool.append(chosen_cus)
                    break

            # 更新cost saving（只需更新partial_route上的cost_saving）
            # 删除原本的cost saving
            reserved_items = []
            for route, cus, cost_saving in saving_of_route_and_pos:
                if route != chosen_route or (cus.no not in first_route and cus.no not in second_route):
                    if cus != chosen_cus:
                        reserved_items.append((route, cus, cost_saving))

            cost_matrix = chosen_route.vehicle.cost_matrix
            for rt in [first_route, second_route]:
                for i in range(1, len(rt) - 1):
                    cus = self.customers[rt[i]]
                    front = self.customers[rt[i - 1]]
                    after = self.customers[rt[i + 1]]
                    cost_saving = cost_matrix[front.no][cus.no] + \
                                  cost_matrix[cus.no][after.no] - \
                                  cost_matrix[front.no][after.no]
                    reserved_items.append((chosen_route, cus, cost_saving))
            saving_of_route_and_pos = reserved_items

        partial_routes = remove_empty_partial_paths(partial_routes)

        return partial_routes, remove_cus_pool

    def time_operator(self, routes: list[Route], D: float):
        partial_routes = {route: [[0] + [cus.no for cus in route.customers] + [0]] for route in routes}
        # 选取时间上相近的点
        remove_cus_num = self.remove_cus_num
        remove_cus_pool = []
        start_time_of_cus = dict()
        end_time_of_cus = dict()
        counter = 0
        ts = random.uniform(routes[0].depot.time_window[0], routes[0].depot.time_window[1])

        for route in routes:
            route.cal_service_start_time()
            for i in range(len(route.customers)):
                cus = route.customers[i]
                start_time_of_cus[route, cus] = route.service_start_time[i]

        for route in routes:
            i = len(route.customers) - 1
            next_cus = route.depot
            next_end_time = route.depot.time_window[1]
            time_matrix = route.vehicle.time_matrix
            while i >= 0:
                cus = route.customers[i]
                end_time = min(cus.time_window[1], next_end_time - time_matrix[cus.no][next_cus.no] - cus.service_time)
                end_time_of_cus[route, cus] = end_time
                next_cus = cus
                next_end_time = end_time
                i -= 1

        vi_of_cus = []
        for route, cus in start_time_of_cus:
            if ts < start_time_of_cus[route, cus]:
                vi_of_cus.append((route, cus, start_time_of_cus[route, cus] - ts))
            elif ts > end_time_of_cus[route, cus]:
                vi_of_cus.append((route, cus, ts - end_time_of_cus[route, cus]))
            else:
                vi_of_cus.append((route, cus, 0))

        while counter < remove_cus_num:
            rank = math.ceil(len(vi_of_cus) * random.random() ** D) - 1
            # 删除顾客并进行相应处理
            chosen_route = vi_of_cus[rank][0]
            chosen_cus = vi_of_cus[rank][1]
            first_route = []
            second_route = []
            for i in range(len(partial_routes[chosen_route])):
                partial_route = partial_routes[chosen_route][i]
                if chosen_cus.no in partial_route:
                    first_route, second_route = split_at_cus_no(partial_route, [chosen_cus.no])
                    partial_routes[chosen_route][i] = first_route
                    partial_routes[chosen_route].append(second_route)
                    break
            remove_cus_pool.append(chosen_cus)
            counter += 1
            # 更新相应路径的start_time和end_time，重新计算vi_of_cus
            new_vi_of_cus = []
            for route, cus, vi in vi_of_cus:
                if route != chosen_route or (cus.no not in first_route and cus.no not in second_route):
                    if cus != chosen_cus:
                        new_vi_of_cus.append((route, cus, vi))
            # 重新计算该路径上所有片段的start_time和end_time
            for partial_route in [first_route, second_route]:
                partial_route_without_depot = [cus_no for cus_no in partial_route if cus_no != 0]
                new_start_time = []
                new_end_time = []
                time_matrix = chosen_route.vehicle.time_matrix
                last_cus = chosen_route.depot
                last_start_time = chosen_route.depot.time_window[0]
                i = 0
                while i < len(partial_route_without_depot):
                    cus = self.customers[partial_route_without_depot[i]]
                    start_time = max(cus.time_window[0],
                                     last_start_time + last_cus.service_time +
                                     time_matrix[last_cus.no][cus.no])
                    new_start_time.append(start_time)
                    last_cus = cus
                    last_start_time = start_time
                    i += 1
                next_cus = chosen_route.depot
                next_end_time = chosen_route.depot.time_window[1]
                i = len(partial_route_without_depot) - 1
                while i >= 0:
                    cus = self.customers[partial_route_without_depot[i]]
                    end_time = min(cus.time_window[1],
                                   next_end_time - time_matrix[cus.no][next_cus.no] - cus.service_time)
                    new_end_time.append(end_time)
                    next_cus = cus
                    next_end_time = end_time
                    i -= 1
                new_end_time.reverse()
                for i in range(len(new_start_time)):
                    if ts < new_start_time[i]:
                        vi = new_start_time[i] - ts
                    elif ts > new_end_time[i]:
                        vi = ts - new_end_time[i]
                    else:
                        vi = 0
                    cus = self.customers[partial_route_without_depot[i]]
                    new_vi_of_cus.append((chosen_route, cus, vi))

            vi_of_cus = new_vi_of_cus

        partial_routes = remove_empty_partial_paths(partial_routes)

        return partial_routes, remove_cus_pool

    def large_neighborhood_search(self, eta: float, psi1: float, psi2: float,
                                  lamda: float, alpha1: float, alpha2: float,
                                  mu: float, D: float = 35,
                                  use_dp_to_reorder=False, use_BAC=True, time_limit:float = None) -> tuple[float, list[Route]]:
        if time_limit is None:
            time_limit = self.time_limit

        start_time = time.time()

        # 对初始解进行大规模邻域搜索以改进解的质量
        routes = self.constructive_heuristic(eta, psi1, psi2, lamda,
                                             alpha1, alpha2, mu, use_dp_to_reorder)
        # print(check_solution_feasibility(routes, self.customers[1:]))
        best_routes = routes
        # 计算当前的目标函数
        best_obj = 0.0
        for route in best_routes:
            best_obj += route.get_total_cost()

        # destruction: 注意，原本的路径经过破坏后会变成路径片段
        # 为4种操作算子赋初始权重
        weights_of_operator = [5] * 4
        f_rp = 1.0

        while True:
            # 依概率抽取操作算子
            chosen_operator = random.choices(range(4), weights=weights_of_operator)[0]

            if chosen_operator == 0:
                # print("proximity_operator")
                partial_routes, remove_cus_pool = self.proximity_operator(best_routes, D)
            elif chosen_operator == 1:
                # print("route_portion_operator")
                partial_routes, remove_cus_pool = self.route_portion_operator(best_routes, D, f_rp)
                f_rp *= self.remove_cus_num / len(remove_cus_pool)
            elif chosen_operator == 2:
                # print("longest_detour_operator")
                partial_routes, remove_cus_pool = self.longest_detour_operator(best_routes, D)
            else:
                # print("time_operator")
                partial_routes, remove_cus_pool = self.time_operator(best_routes, D)

            # 构建y和x根据partial_routes进行固定的模型
            model = LBBD(self.instance, use_UCF=True, use_VI=True, use_LNS=False)

            # 对y和x进行固定
            available_vk_of_vehicle = {v: list(range(1, v.vehicle_num + 1)) for v in self.vehicles}
            for route in partial_routes:
                v = route.vehicle
                # 查看路径是否启用
                cus_in_route = []
                for partial_route in partial_routes[route]:
                    for cus_no in partial_route:
                        if cus_no != 0:
                            cus_in_route.append(cus_no)
                if len(cus_in_route) > 0:
                    # 启用路径
                    vk = available_vk_of_vehicle[v].pop(0)
                    model.y[v, vk, 0].lb = 1
                    # print(v.type_id, vk)
                    # print(route)
                    for partial_route in partial_routes[route]:
                        # print(partial_route)
                        for i in range(1, len(partial_route)):
                            last_cus = partial_route[i - 1]
                            cus = partial_route[i]
                            model.x_of_master_p[v, vk, last_cus, cus].lb = 1
            # 求解模型
            obj, routes = model.solve(time_limit=max(time_limit - (time.time() - start_time), 1e-3),
                                      use_bac=use_BAC)

            if obj > 0 and obj < best_obj:
                best_obj = obj
                # print(best_obj)
                best_routes = routes

            # 调整选中算子的权重
            weights_of_operator[chosen_operator] += 1

            if time.time() - start_time > time_limit:
                break

        print(f"Finish constructing initial solution: {best_obj}")

        return best_obj, best_routes


if __name__ == '__main__':
    # test
    import os
    from check_feasibility import check_solution_feasibility

    random.seed(0)

    # 获取文件夹下所有文件和文件夹的名字
    instance_files = []
    for folder_path in ['HVRPTW Instances/25 customers', 'HVRPTW Instances/50 customers', 'HVRPTW Instances/100 customers']:
        files_and_dirs = os.listdir(folder_path)
        # 过滤出所有文件
        txt_files = [folder_path + '/' + file for file in files_and_dirs if
                     os.path.isfile(os.path.join(folder_path, file))]
        instance_files.extend(txt_files)

    # for file_name in instance_files[-72:]:  # 为DP限制求解时间后，可以适用于所有算例
    for file_name in instance_files[:-72]:  # 为DP限制求解时间后，可以适用于所有算例
        start_time = time.time()
        instance = HVRPTWInstance(file_name)
        print(instance.instance_name)
        Route.depot = instance.customers[0]
        #
        # print(instance.customers[63])
        # print(instance.customers[20])
        # print(instance.vehicles[1].time_matrix[63][20])

        lns = LNS(instance)
        print("Time limit: ", lns.time_limit)
        # routes = lns.constructive_heuristic(psi1=0.49, psi2=0.51,
        #                                     eta=0.4, lamda=0, alpha1=0,
        #                                     alpha2=1.0, mu=0,
        #                                     use_dp_to_reorder=False)
        obj, routes = lns.large_neighborhood_search(psi1=0.49, psi2=0.51, eta=0.4, lamda=0, alpha1=0,
                                                    alpha2=1.0, mu=0, use_dp_to_reorder=False, use_BAC=True)
        total_cost = 0.0
        for route in routes:
            total_cost += route.get_total_cost()
        print("Cost: ", total_cost)
        print("Feasiblity: ", check_solution_feasibility(routes, instance.customers[1:]))
        print(time.time() - start_time)
        print()

    # instance = HVRPTWInstance("HVRPTW Instances/25 customers/C103.25B.txt")
    # print(instance.instance_name)
    # Route.depot = instance.customers[0]
    #
    # lns = LNS(instance)
    # obj, routes = lns.large_neighborhood_search(psi1=0.49, psi2=0.51, eta=0.4,
    #                                             lamda=0, alpha1=0,
    #                                             alpha2=1.0, mu=0,
    #                                             use_dp_to_reorder=False,
    #                                             use_BAC=False)
