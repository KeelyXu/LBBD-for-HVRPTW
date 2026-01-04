def check_solution_feasibility(routes, customers):
    # 检查是否所有点都被访问且仅被访问一次
    visit_cus = []
    # 检查解的可行性
    for route in routes:
        # 检查负载可行性
        route.cal_service_start_time()
        route.cal_total_load()
        if not route.check_load_feasibility():
            print("load infeasible")
            print(route.vehicle.capacity)
            print(route.total_load)
            return False
        # 检查时间窗可行性
        if not route.check_tw_feasibility():
            print("tw infeasible")
            print(route)
            return False
        for cus in route.customers:
            if cus in visit_cus:
                print("some customers visited more than once")
                print(cus.no)
                return False
            visit_cus.append(cus)
    if not set(visit_cus) == set(customers):
        print("Not all customers are covered")
        exit(-1)
    return True