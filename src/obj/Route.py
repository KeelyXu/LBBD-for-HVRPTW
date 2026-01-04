from obj.Customer import Customer
from obj.Vehicle import Vehicle


class Route:

    depot = None

    def __init__(self, vehicle: Vehicle, vehicle_id: int, customers: list[Customer] = None,
                 cal_service_start_time=False, cal_total_load=False):
        if customers is None:
            self.customers = []
        else:
            self.customers = customers
        self.vehicle_type = vehicle.type_id
        self.vehicle_id = vehicle_id
        self.vehicle = vehicle
        if not cal_service_start_time:
            self.service_start_time = None
        else:
            self.cal_service_start_time()
        if not cal_total_load:
            self.total_load = None
        else:
            self.cal_total_load()

    def __str__(self):
        info_s = f"vehicle_type: {self.vehicle_type}, vehicle_id: {self.vehicle_id}\n"

        if len(self.customers) == 0:
            return info_s + "未启用"
        s = "route: 0"
        for customer in self.customers:
            s += f" -> {customer.no}"
        s += " -> 0"
        return info_s + s

    def cal_service_start_time(self):
        # 计算路线中每个顾客的服务开始时间
        self.service_start_time = []
        last_start_time = Route.depot.time_window[0]
        last_cus = Route.depot
        for cus in self.customers:
            start_time = max(last_start_time + last_cus.service_time + self.vehicle.time_matrix[last_cus.no][cus.no],
                             cus.time_window[0])
            self.service_start_time.append(start_time)
            last_cus = cus
            last_start_time = start_time
        return self.service_start_time

    def check_tw_feasibility(self):
        if self.service_start_time is None:
            self.cal_service_start_time()
        for i in range(len(self.customers)):
            cus = self.customers[i]
            if self.service_start_time[i] > cus.time_window[1]:
                return False
        # 注意，还要检查返回车厂的时间是否超时
        if len(self.customers) > 0:
            last_cus = self.customers[-1]
            time_matrix = self.vehicle.time_matrix
            if self.service_start_time[-1] + last_cus.service_time + time_matrix[last_cus.no][0] > self.depot.time_window[1]:
                return False
        return True

    def check_load_feasibility(self):
        if self.total_load is None:
            self.cal_total_load()
        if self.total_load > self.vehicle.capacity:
            return False
        return True

    def update_service_start_time(self, from_id: int = 0) -> bool:
        is_feasible = True
        # 默认已经调用过cal_service_start_time
        if from_id == 0:
            last_start_time = Route.depot.time_window[0]
            last_cus = Route.depot
        else:
            last_start_time = self.service_start_time[from_id - 1]
            last_cus = self.customers[from_id - 1]

        for i in range(from_id, len(self.customers)):
            cus = self.customers[i]
            start_time = max(last_start_time + last_cus.service_time +
                             self.vehicle.time_matrix[last_cus.no][cus.no],
                             cus.time_window[0])
            if start_time > cus.time_window[1]:
                is_feasible = False
            self.service_start_time[i] = start_time
            last_cus = cus
            last_start_time = start_time

        # 检查返回depot时有没有超时
        if last_start_time + last_cus.service_time + self.vehicle.time_matrix[last_cus.no][0] > self.depot.time_window[1]:
            is_feasible = False

        return is_feasible

    def get_tw_infeasibility(self, from_id: int):
        if self.service_start_time is None:
            self.cal_service_start_time()
        if len(self.customers) == 0:
            return 0.0
        inf1 = 0
        for i in range(from_id, len(self.customers)):
            iter_cus = self.customers[i]
            tw_infeasibility = max(self.service_start_time[i] - iter_cus.time_window[1], 0)
            inf1 += tw_infeasibility
        time_matrix = self.vehicle.time_matrix
        last_cus = self.customers[-1]
        inf1 += max(self.service_start_time[-1] + last_cus.service_time +
                    time_matrix[last_cus.no][0] - self.depot.time_window[1], 0)
        return inf1

    def cal_total_load(self):
        self.total_load = 0
        for cus in self.customers:
            self.total_load += cus.demand
        return self.total_load

    def insert_and_update(self, pos: int, customer: Customer):
        self.customers.insert(pos, customer)
        self.service_start_time.insert(pos, 0.0)
        self.total_load += customer.demand
        self.update_service_start_time(from_id=pos)

    def delete_and_update(self, pos: int):
        del_cus = self.customers[pos]
        self.total_load -= del_cus.demand
        del self.customers[pos]
        del self.service_start_time[pos]
        self.update_service_start_time(from_id=pos)

    def get_total_cost(self):
        if len(self.customers) == 0:
            return 0.0
        total_cost = self.vehicle.fixed_cost
        for i in range(len(self.customers)):
            cus = self.customers[i]
            if i == 0:
                last_cus = self.depot
            else:
                last_cus = self.customers[i - 1]
            total_cost += self.vehicle.cost_matrix[last_cus.no][cus.no]
        total_cost += self.vehicle.cost_matrix[self.customers[-1].no][0]
        return total_cost
