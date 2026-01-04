class Customer:

    def __init__(self, no: int, demand: float,
                 time_window: tuple[float, float], service_time: float):

        self.no = no
        self.demand = demand
        self.time_window = time_window
        self.service_time = service_time

    def __str__(self):
        return (f"Customer {self.no}: demand = {self.demand}, "
                f"time_window = {self.time_window}, service_time = {self.service_time}")