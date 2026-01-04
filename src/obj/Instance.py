from obj.Customer import Customer
from obj.Vehicle import Vehicle


class HVRPTWInstance:
    """用于读入Ramon等人提出HVRPTW算例"""

    def __init__(self, instance_file: str):
        with open(instance_file, "r") as f:  # 打开文件
            lines = f.readlines()

        self.instance_name = instance_file.split('/')[-1].rstrip('.txt')
        cus_num = int(lines[0].split()[0])
        vehicle_type_num = int(lines[0].split()[1])
        self.cus_num = cus_num
        self.vehicle_type_num = vehicle_type_num
        self.tw_density = float(lines[1].split()[0].rstrip('%')) / 100
        self.tw_width = float(lines[1].split()[1])

        # get customers
        self.customers = []
        iter_line_id = 7
        for i in range(cus_num + 1):
            cus_info = lines[iter_line_id + i].split()
            cus_demand = float(cus_info[0])
            cus_tw = (float(cus_info[1]), float(cus_info[2]))
            cus_service_time = float(cus_info[3])
            customer = Customer(i, cus_demand, cus_tw, cus_service_time)
            self.customers.append(customer)
        iter_line_id += cus_num + 1

        # get cost matrix
        cost_matrix = []
        iter_line_id += 1
        for i in range(cus_num + 1):
            cost_list = [float(item) for item in lines[iter_line_id + i].split()]
            cost_matrix.append(cost_list)
        iter_line_id += cus_num + 1

        # get time matrix
        time_matrix = []
        iter_line_id += 1
        for i in range(cus_num + 1):
            time_list = [float(item) for item in lines[iter_line_id + i].split()]
            time_matrix.append(time_list)

        # get vehicles
        self.vehicles = []
        fixed_costs = [float(item) for item in lines[3].split()]
        capacities = [float(item) for item in lines[4].split()]
        vehicle_num = [int(item) for item in lines[5].split()]
        for i in range(vehicle_type_num):
            vehicle = Vehicle(i + 1, fixed_costs[i], capacities[i], vehicle_num[i],
                              cost_matrix, time_matrix)
            self.vehicles.append(vehicle)

    def __str__(self):
        s = "\n" + "=" * 80 + "\n"
        s += "Instance " + self.instance_name + "\n"
        s += f"Customer Num = {len(self.customers) - 1}\tVehicle Type Num = {len(self.vehicles)}\n"
        s += f"TW density = {round(self.tw_density * 100, 2)}%\tTW width = {self.tw_width}%\n\n"
        for vehicle in self.vehicles:
            s += vehicle.__str__()
            s += "\n"
        s += "-" * 80 + "\n"
        for customer in self.customers:
            s += customer.__str__()
            s += "\n"
        s += "=" * 80 + "\n"
        return s


if __name__ == "__main__":
    # test
    instance = HVRPTWInstance("../../HVRPTW Instances/25 customers/C101.25A.txt")
    print(instance)
