def transform_2d_list_to_string(lst: list[list[float]]):
    # 用于将二维数组转为可整齐打印的字符串
    max_width = max(len(str(item)) for row in lst for item in row)
    s = ""
    for row in lst:
        formatted_row = ' '.join(str(item).ljust(max_width) for item in row)
        s += formatted_row + "\n"
    return s


class Vehicle:

    def __init__(self, type_id: int, fixed_cost: float, capacity: float,
                 vehicle_num: int, cost_matrix: list[list[float]], time_matrix: list[list[float]]):
        self.type_id = type_id
        self.fixed_cost = fixed_cost
        self.capacity = capacity
        self.vehicle_num = vehicle_num
        self.cost_matrix = cost_matrix
        self.time_matrix = time_matrix

    def __str__(self):
        s = "*" * 80 + "\n"
        s += (f"Vehicle Type {self.type_id}: fixed_cost = {self.fixed_cost}, "
             f"capacity = {self.capacity}, vehicle_num = {self.vehicle_num}\n")
        s += "-" * 80 + "\n"
        s += "cost_matrix\n"
        s += "-" * 80 + "\n"
        s += transform_2d_list_to_string(self.cost_matrix)
        s += "-" * 80 + "\n"
        s += "time_matrix\n"
        s += "-" * 80 + "\n"
        s += transform_2d_list_to_string(self.time_matrix)
        s += "*" * 80
        return s
