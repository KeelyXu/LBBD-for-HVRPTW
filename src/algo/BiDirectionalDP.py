import time

from obj.Route import Route
from obj.Customer import Customer


class Label:

    def __init__(self, last_visit_cus: Customer, visit_vec: list[int], cost: float):
        self.visit_vec = visit_vec
        self.last_visit_cus = last_visit_cus
        self.cost = cost
        self.dominated = False

    def __str__(self):
        s = (f"visit_vec = {self.visit_vec}, last_visit_cus = {self.last_visit_cus.no}, "
             f"cost = {self.cost}, dominated: {self.dominated}")
        return s


class ForwardLabel(Label):

    def __init__(self, earliest_start_time: float, last_visit_cus: Customer,
                 customer_num: int = None, visit_vec: list[int] = None,
                 cost: float = 0, visited_cus=None):
        if visit_vec is None:
            visit_vec = [0] * (customer_num + 2)
            visit_vec[0] = 1
        super().__init__(last_visit_cus, visit_vec, cost)
        if visited_cus is None:
            self.visited_cus = {0}
        else:
            self.visited_cus = visited_cus
        self.earliest_start_time = earliest_start_time
        self.label_type = 'F'

    def __str__(self):
        s = super().__str__()
        s += f", visited_cus = {self.visited_cus}, earliest_start_time = {self.earliest_start_time}"
        return s


class BackwardLabel(Label):

    def __init__(self, latest_start_time: float, last_visit_cus: Customer,
                 customer_num: int = None, visit_vec: list[int] = None,
                 cost: float = 0, visited_cus=None):
        if visit_vec is None:
            visit_vec = [0] * (customer_num + 2)
            visit_vec[-1] = 1
        super().__init__(last_visit_cus, visit_vec, cost)
        if visited_cus is None:
            self.visited_cus = {-1}
        else:
            self.visited_cus = visited_cus
        self.latest_start_time = latest_start_time
        self.label_type = 'B'

    def __str__(self):
        s = super().__str__()
        s += f", visited_cus = {self.visited_cus}, latest_start_time = {self.latest_start_time}"
        return s


def dominance_check(new_label: Label, for_labels_of_node: list[Label],
                    back_labels_of_node: list[Label],
                    for_labels: list[Label], back_labels: list[Label]):
    for_labels_dominated = []
    back_labels_dominated = []
    if new_label.label_type == 'F':
        for label in for_labels_of_node:
            if new_label.earliest_start_time <= label.earliest_start_time and \
                new_label.cost <= label.cost and label.visited_cus.issubset(new_label.visited_cus):
                # label is dominated by new_label
                label.dominated = True
                for_labels_dominated.append(label)
            if label.earliest_start_time <= new_label.earliest_start_time and \
                    label.cost <= new_label.cost and new_label.visited_cus.issubset(label.visited_cus):
                return
        for label in for_labels_dominated:
            for_labels_of_node.remove(label)
        for_labels_of_node.append(new_label)
        for_labels.append(new_label)

    if new_label.label_type == 'B':
        for label in back_labels_of_node:
            if new_label.latest_start_time >= label.latest_start_time and \
                new_label.cost <= label.cost and label.visited_cus.issubset(new_label.visited_cus):
                # label is dominated by new_label
                label.dominated = True
                back_labels_dominated.append(label)
            if label.latest_start_time >= new_label.latest_start_time and \
                label.cost <= label.cost and new_label.visited_cus.issubset(label.visited_cus):
                return
        for label in back_labels_dominated:
            back_labels_of_node.remove(label)
        back_labels_of_node.append(new_label)
        back_labels.append(new_label)


def reorder(route: Route, time_limit: float = 5) -> Route:
    start_time = time.time()

    time_matrix = route.vehicle.time_matrix
    cost_matrix = route.vehicle.cost_matrix
    cus_num = len(route.customers)
    max_feasible_arrival_times = [cus.time_window[1] + time_matrix[cus.no][0] for cus in route.customers]
    T = min(max(max_feasible_arrival_times), route.depot.time_window[1])
    T_bound = T / 2
    # 计算两个start_time之间最大的gap
    max_gaps = []
    for i in range(len(route.customers)):
        for j in range(len(route.customers)):
            if i == j:
                continue
            # 考虑从顾客点i到顾客点j
            cus1 = route.customers[i]
            cus2 = route.customers[j]
            # 注意，还有可能等待
            max_gap = max(cus1.service_time + time_matrix[cus1.no][cus2.no], cus2.time_window[0] - cus1.time_window[0])
            max_gaps.append(max_gap)
    if len(max_gaps) > 0:
        G = max(max_gaps)
    else:
        G = T_bound
    for_labels = [ForwardLabel(route.depot.time_window[0], route.depot, customer_num=cus_num)]
    back_labels = [BackwardLabel(route.depot.time_window[1], route.depot, customer_num=cus_num)]
    # 每个节点需保存以当前节点为最后访问节点的标签数组
    for_labels_of_node = {cus.no: [] for cus in route.customers}
    back_labels_of_node = {cus.no: [] for cus in route.customers}
    # 建立顾客id与顺序索引的映射
    index_of_cus_no = {route.customers[i].no: i + 1 for i in range(len(route.customers))}
    index_of_cus_no[0] = 0
    # for_labels_of_node[0] = for_labels
    # back_labels_of_node[cus_num + 1] = back_labels
    while True:
        labels = for_labels + back_labels   # 本轮需要探索的标签（上一轮中新加入的label）
        for_labels = []     # 实际上是后续还需要进行extend的forward标签
        back_labels = []    # 实际上是后续还需要进行extend的backward标签
        if len(labels) == 0:
            break
        for label in labels:
            if time.time() - start_time > time_limit:
                return route
            if label.dominated:
                continue
            # forward label extension
            if label.label_type == 'F':
                for j in range(1, cus_num + 1):
                    if label.visit_vec[j] == 0:
                        cus = route.customers[j - 1]
                        next_arrival_time = (label.earliest_start_time + label.last_visit_cus.service_time +
                                             time_matrix[label.last_visit_cus.no][cus.no])
                        new_start_time = max(next_arrival_time, cus.time_window[0])
                        new_visit_vec = label.visit_vec[:]
                        new_visit_vec[j] = new_visit_vec[index_of_cus_no[label.last_visit_cus.no]] + 1
                        new_cost = label.cost + cost_matrix[label.last_visit_cus.no][cus.no]
                        new_visited_cus = label.visited_cus.union({cus.no})
                        new_label = ForwardLabel(new_start_time, cus, visit_vec=new_visit_vec, cost=new_cost, visited_cus=new_visited_cus)
                        # check feasibility
                        if next_arrival_time <= T_bound and new_start_time <= cus.time_window[1]:
                            dominance_check(new_label, for_labels_of_node[cus.no], back_labels_of_node[cus.no],
                                            for_labels, back_labels)
            # backward label extension
            else:
                for j in range(1, cus_num + 1):
                    if label.visit_vec[j] == 0:
                        cus = route.customers[j - 1]
                        if label.visit_vec[j] == 0:
                            next_arrival_time = (label.latest_start_time - cus.service_time -
                                                 time_matrix[cus.no][label.last_visit_cus.no])
                            new_start_time = min(next_arrival_time, cus.time_window[1])
                            new_visit_vec = label.visit_vec[:]
                            if label.last_visit_cus.no == 0:
                                idx = cus_num + 1
                            else:
                                idx = index_of_cus_no[label.last_visit_cus.no]
                            new_visit_vec[j] = new_visit_vec[idx] + 1
                            new_cost = label.cost + cost_matrix[cus.no][label.last_visit_cus.no]
                            new_visited_cus = label.visited_cus.union({cus.no})
                            new_label = BackwardLabel(new_start_time, cus, visit_vec=new_visit_vec, cost=new_cost, visited_cus=new_visited_cus)
                            # check feasibility
                            if next_arrival_time >= T_bound - G and new_start_time >= cus.time_window[0]:
                                dominance_check(new_label, for_labels_of_node[cus.no], back_labels_of_node[cus.no],
                                                for_labels, back_labels)

    # label joining
    route1_route2_cost = []
    for cus in route.customers:
        i = cus.no
        for_labels = for_labels_of_node[i]
        back_labels = back_labels_of_node[i]
        sorted_for_labels = sorted(for_labels, key=lambda x: len(x.visited_cus), reverse=True)
        sorted_back_labels = sorted(back_labels, key=lambda x: len(x.visited_cus))
        left = 0
        for label in sorted_for_labels:
            indices = binary_search(sorted_back_labels, cus_num + 3 - len(label.visited_cus), left)
            if len(indices) > 0:
                left = indices[-1]
                for idx in indices:
                    # 检查是否所有顾客点都被访问，且时间窗满足条件
                    label2 = sorted_back_labels[idx]
                    if label.visited_cus.intersection(label2.visited_cus) == {i} and \
                        label.earliest_start_time <= label2.latest_start_time:
                        route1_route2_cost.append((label, label2, label.cost + label2.cost))

    if len(route1_route2_cost) == 0:
        for cus in route.customers[3:4]:
            i = cus.no
            print('-' * 100)
            print(i)
            for_labels = for_labels_of_node[i]
            back_labels = back_labels_of_node[i]
            for label in for_labels:
                print(label)
            print('-' * 100)
            for label in back_labels:
                print(label)
            print('-' * 100)
        return None

    # 选择cost最小的路径
    best_route1_route2_cost = min(route1_route2_cost, key=lambda x: x[2])
    # 还原路径
    visit_vec1 = best_route1_route2_cost[0].visit_vec
    visit_vec2 = best_route1_route2_cost[1].visit_vec
    new_route = [None] * cus_num
    for i in range(1, len(visit_vec1) - 1):
        if visit_vec1[i] >= 2:
            new_route[visit_vec1[i] - 2] = route.customers[i - 1]
    for i in range(1, len(visit_vec2) - 1):
        if visit_vec2[i] >= 2:
            new_route[cus_num + 1 - visit_vec2[i]] = route.customers[i - 1]
    new_route = Route(route.vehicle, route.vehicle_id, new_route,
                      cal_service_start_time=True, cal_total_load=True)
    return new_route


def binary_search(sorted_labels, target, left: int):
    # 找到与target相等的最小的索引（注意，可能有多个）
    right = len(sorted_labels) - 1

    while left <= right:
        mid = left + (right - left) // 2
        mid_val = len(sorted_labels[mid].visited_cus)

        if mid_val == target:
            # 搜索到的索引集合
            indices = []
            left = mid - 1
            right = mid + 1
            while left >= 0:
                if len(sorted_labels[left].visited_cus) == target:
                    indices.append(left)
                    left -= 1
                else:
                    break
            indices.append(mid)
            while right < len(sorted_labels):
                if len(sorted_labels[right].visited_cus) == target:
                    indices.append(right)
                    right += 1
                else:
                    break
            return indices
        elif mid_val < target:
            left = mid + 1
        else:
            right = mid - 1

    return []


if __name__ == '__main__':
    # test
    from obj import HVRPTWInstance
    from itertools import permutations
    import random

    def __brute_solve(customers):
        # 暴力求解TSPTW，仅用于验证算法的正确性
        min_cost = 1e8
        best_route = None
        for customer_order in list(permutations(customers)):
            route = Route(instance.vehicles[0], 1, customer_order, cal_service_start_time=True)
            if not route.check_tw_feasibility():
                # 当前解不可行（违反时间窗约束）
                continue
            cost = route.get_total_cost()
            if cost < min_cost:
                best_route = route
                min_cost = cost
        return best_route

    instance = HVRPTWInstance("HVRPTW Instances/25 customers/C101.25A.txt")
    Route.depot = instance.customers[0]
    # 随机生成测试路径
    random.seed(0)

    for cus_size in range(2, 10):
        # 乱序顾客点
        for iter in range(20):
            cus_in_random = random.sample(instance.customers[1:], cus_size)
            print([cus.no for cus in cus_in_random])
            new_route1 = __brute_solve(cus_in_random)

            rt = Route(instance.vehicles[0], 1, cus_in_random)
            new_route2 = reorder(rt)
            if new_route1.__str__() == new_route2.__str__():
                print(True)
            else:
                print(new_route1)
                print(new_route2)
                exit(-1)
            print()
