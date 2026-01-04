import time
from gurobipy import quicksum, Model, GRB

from obj.Instance import HVRPTWInstance
from algo.ConflictGraph import ConflictGraph
from algo.BaseModel import HVRPTW_Model
from algo.HFVRPTWHeuristic import HFVRPTWHeuristic


class LBBD(HVRPTW_Model):

    """Logit Benders模型"""

    def __init__(self, instance: HVRPTWInstance, gap: float = 1e-5,
                 heuristic_time_limit: float = None, use_heuristic=False,
                 use_UCF=True, use_VI=True, use_LNS=True):
        super().__init__()
        vehicles = instance.vehicles
        cus_num = len(instance.customers)
        customers = instance.customers
        self.conflict_graphs = None
        self.LB = 0
        self.UB = 1e10
        self.gap = gap
        self.x_of_master_p = None
        self.w = dict()
        self.x = dict()
        self.initial_cost = None
        self.initial_route = None
        # 创建辅助集合
        edges = [(i, j) for i in range(cus_num) for j in range(cus_num) if
                 i != j]
        demands = {cus.no: cus.demand for cus in instance.customers}
        C = list(range(1, cus_num))
        N = list(range(cus_num))

        # 建立主问题模型
        master_p = Model("GAP Master")
        # 创建决策变量
        y = {(v, vk, i): master_p.addVar(vtype='B', name=f"y^({v.type_id},{vk})_{i}")
             for v in vehicles for vk in range(1, v.vehicle_num + 1) for i in N}
        sigma = {(v, vk): master_p.addVar(vtype='C', name=f"sigma^({v.type_id},{vk})")
                 for v in vehicles for vk in range(1, v.vehicle_num + 1)}
        # 添加目标函数
        sum_fixed_cost = quicksum([v.fixed_cost * y[v, vk, 0] for v in vehicles for vk in range(1, v.vehicle_num + 1)])
        sum_variable_cost_lb = quicksum([sigma[v, vk] for v in vehicles for vk in range(1, v.vehicle_num + 1)])
        # (11): 最小化固定成本和可变成本下界
        master_p.setObjective(sum_fixed_cost + sum_variable_cost_lb, GRB.MINIMIZE)

        # 添加约束条件
        # (12): 保证车辆不超载
        for v in vehicles:
            for vk in range(1, v.vehicle_num + 1):
                master_p.addConstr(quicksum([demands[i] * y[v, vk, i] for i in C]) <= v.capacity * y[v, vk, 0],
                                   name=f"Cons(12)_{v.type_id}_{vk}")
        # (13): 确保每个顾客点被服务且仅被服务一次
        for i in C:
            master_p.addConstr(quicksum([y[v, vk, i] for v in vehicles for vk in range(1, v.vehicle_num + 1)]) == 1,
                               name=f"Cons(13)_{i}")
        # (14): 确保各类车辆的使用数目不超过相应的车辆数
        for v in vehicles:
            master_p.addConstr(quicksum([y[v, vk, 0] for vk in range(1, v.vehicle_num + 1)]) <= v.vehicle_num,
                               name=f"Cons(14)_{v.type_id}")

        # 约束(15)将在后续通过子问题求解逐步加入，约束(16)(17)已包含在变量定义中

        # 为防止出现对称解的结构，再增加相应约束
        for v in vehicles:
            for vk in range(1, v.vehicle_num):
                master_p.addConstr(y[v, vk, 0] >= y[v, vk+1, 0], name=f"Cons(Symmetric)_{v.type_id}_{vk}")

        if use_UCF:
            # 引入子问题的部分变量及松弛形式
            x = {(v, vk, i, j): master_p.addVar(vtype='B', name=f"x^({v.type_id},{vk})_({i},{j})")
                 for v in vehicles for vk in range(1, v.vehicle_num + 1) for
                 i, j in edges}
            # 以下约束为子问题的松弛形式
            # (35)
            for v in vehicles:
                for vk in range(1, v.vehicle_num + 1):
                    for j in N:
                        master_p.addConstr(quicksum([x[v, vk, i, j] for i in N if i != j]) == y[v, vk, j],
                                           name=f"Cons(35)_{v.type_id}_{vk}_{j}")
            # (36)
            for v in vehicles:
                for vk in range(1, v.vehicle_num + 1):
                    for i in N:
                        master_p.addConstr(quicksum([x[v, vk, i, j] for j in N if i != j]) == y[v, vk, i],
                                           name=f"Cons(36)_{v.type_id}_{vk}_{i}")
            # (37)
            for v in vehicles:
                time_matrix = v.time_matrix
                for vk in range(1, v.vehicle_num + 1):
                    for i, j in edges:
                        if j != 0:
                            master_p.addConstr(x[v, vk, i, j] * (customers[i].time_window[0] +
                                               customers[i].service_time + time_matrix[i][j] -
                                               customers[j].time_window[1]) <= 0, name=f"Cons(37)_{v.type_id}_{vk}_{i}_{j}")
            # (38)
            for v in vehicles:
                for vk in range(1, v.vehicle_num + 1):
                    master_p.addConstr(sigma[v, vk] >= quicksum([v.cost_matrix[i][j] * x[v, vk, i, j] for i, j in edges]),
                                       name=f"Cons(38)_{v.type_id}_{vk}")
            self.x_of_master_p = x

        if use_VI:
            # 添加有效不等式
            if self.conflict_graphs is None:
                self.conflict_graphs = ConflictGraph(instance)
            for v in vehicles:
                cliques = self.conflict_graphs.cliques[v.type_id]
                for vk in range(1, v.vehicle_num + 1):
                    for clique in cliques:
                        master_p.addConstr(quicksum([y[v, vk, i] for i in clique]) <= 1,
                                           name=f"Cons(VI)_{v.type_id}_{vk}")

        if use_heuristic:
            heuristic = HFVRPTWHeuristic(instance)
            cost, routes = heuristic.run()


        if use_LNS:
            from algo.LNS import LNS
            # 使用LNS获得问题一个比较好的解作为初始解
            if self.conflict_graphs is None:
                self.conflict_graphs = ConflictGraph(instance)
            cost, routes = LNS(instance).large_neighborhood_search(psi1=0.49, psi2=0.51,
                                                                   eta=0.4, lamda=0,
                                                                   alpha1=0, alpha2=1.0,
                                                                   mu=0, use_dp_to_reorder=False)

        if use_heuristic or use_LNS:
            self.initial_cost = cost
            self.initial_route = routes
            # 更新上界
            self.UB = cost
            # 根据routes给出的解作为当前的初始解
            # 对y, sigma, x_of_master_p(如有)赋初始值
            for k in y:
                y[k].start = 0
            if self.x_of_master_p is not None:
                for k in self.x_of_master_p:
                    self.x_of_master_p[k].start = 0
                    self.x[k] = 0
            for route in routes:
                for cus in route.customers:
                    y[route.vehicle, route.vehicle_id, cus.no].start = 1
                if len(route.customers) > 0:
                    y[route.vehicle, route.vehicle_id, 0].start = 1
                    fixed_cost = route.vehicle.fixed_cost
                else:
                    fixed_cost = 0.0
                # 注意sigma仅对应于可变成本
                sigma[route.vehicle, route.vehicle_id].start = route.get_total_cost() - fixed_cost
                if self.x_of_master_p is not None and len(route.customers) > 0:  # 如果使用了UCF，还要对x_of_master_p赋值
                    cus_no_lst = [0] + [cus.no for cus in route.customers] + [0]
                    for i in range(len(cus_no_lst) - 1):
                        self.x_of_master_p[route.vehicle, route.vehicle_id,
                                           cus_no_lst[i], cus_no_lst[i + 1]].start = 1
                        self.x[route.vehicle, route.vehicle_id,
                               cus_no_lst[i], cus_no_lst[i + 1]] = 1

        self.master_p = master_p
        self.y = y
        self.sigma = sigma
        self.vehicles = vehicles
        self.customers = customers
        self.edges = edges
        self.best_obj = 1e10

    def solve(self, use_heuristic_dp=True, K: float = None, q: float = None,
              time_limit: float = 600.0, use_bac=True,
              print_master_log=False, print_sub_log=False):
        if use_bac:
            obj, routes = self.__solve_with_bac(use_heuristic_dp, K, q,
                                                time_limit, print_master_log,
                                                print_sub_log)
        else:
            obj, routes = self.__solve_without_bac(use_heuristic_dp, K, q,
                                                   time_limit, print_master_log,
                                                   print_sub_log)
        return obj, routes

    def __solve_with_bac(self, use_heuristic_dp, K, q, time_limit,
                         print_master_log, print_sub_log):
        def callback_wrapper(model, where):
            return self.__callback(model, where, print_sub_log)
        # 在求解主问题时，不必等到找到最优解再生成cut，可以在找到可行解的时候就生成cut
        if not print_master_log:
            self.master_p.setParam('OutputFlag', 0)
        # 使用带callback的logit benders来求解模型
        self.master_p.setParam("LazyConstraints", 1)    # 启用懒约束
        self.master_p.setParam('TimeLimit', time_limit)
        self.master_p.setParam('MIPFocus', 1)
        # 为model添加一些自定义变量
        self.master_p._start_time = time.time()
        self.master_p._time_limit = time_limit
        self.master_p._feasibility_cuts = 0
        self.master_p._optimality_cuts = 0
        self.master_p.optimize(callback_wrapper)
        # self.master_p.computeIIS()
        # # 打印IIS信息
        # print('Constraints in the IIS:')
        # for c in self.master_p.getConstrs():
        #     if c.IISConstr:
        #         print('%s' % c.constrName)
        #
        # print('Variables in the IIS:')
        # for v in self.master_p.getVars():
        #     if v.IISVar:
        #         print('%s' % v.varName)
        if self.master_p.SolCount > 0:
            for key in self.y:
                self.y[key] = self.y[key].x
            routes = self.construct_routes_from_solution()
            return self.master_p.ObjVal, routes
        elif self.initial_cost is not None:    # 使用启发式构建了初始解
            return self.initial_cost, self.initial_route
        else:
            return -1, None

    def __callback(self, model, where, print_sub_log):
        # early_stop = False
        if where == GRB.Callback.MIPSOL:    # 找到了一个新的可行解
            # print("Start solving subproblem")
            # incumbent_obj = model.cbGet(GRB.Callback.MIPSOL_OBJ)
            # print(incumbent_obj)
            incumbent_y = model.cbGetSolution(self.y)
            incumbent_sigma = model.cbGetSolution(self.sigma)
            # sum_fixed_cost = sum([v.fixed_cost * incumbent_y[v, vk, 0] for v in self.vehicles for vk in range(1, v.vehicle_num + 1)])
            sum_variable_cost = sum([incumbent_sigma[v, vk] for v in self.vehicles for vk in range(1, v.vehicle_num + 1)])
            sum_variable_cost_ub = 0
            lazy_cuts = []
            best_w = dict()
            best_x = dict()
            for v in self.vehicles:
                # if early_stop:
                #     print('EARLY STOP!')
                #     break
                cost_matrix = v.cost_matrix
                time_matrix = v.time_matrix
                for vk in range(1, v.vehicle_num + 1):
                    H = []
                    for cus in self.customers:
                        if incumbent_y[v, vk, cus.no] > 0.5:     # 当前顾客在由该车辆进行服务
                            H.append(cus.no)
                    if len(H) > 1:
                        edges_of_H = [(i, j) for i in H for j in H if i != j]
                        # 构建相应的TSPTW子问题
                        sub_p = Model("TSPTW")
                        # 创建子问题决策变量
                        w = {i: sub_p.addVar(vtype='C', name=f"w^({v.type_id},{vk})_{i}",
                                             lb=self.customers[i].time_window[0],
                                             ub=self.customers[i].time_window[1]) for i in H}
                        if self.x_of_master_p is not None:
                            # 如果是LNS调用，可能要求对应的x是固定的，则子问题应与之保持一致
                            x = {(i, j): sub_p.addVar(vtype='B', name=f"x_({i},{j})", lb=self.x_of_master_p[v, vk, i, j].lb) for i, j in edges_of_H}
                        else:
                            x = {(i, j): sub_p.addVar(vtype='B', name=f"x_({i},{j})") for i, j in edges_of_H}
                        # 设置子问题目标函数
                        # (18)
                        sub_p.setObjective(quicksum([cost_matrix[i][j] * x[i, j] for i, j in edges_of_H]))
                        # 设置子问题约束条件
                        # (19)
                        for j in H:
                            sub_p.addConstr(quicksum([x[i, j] for i in H if i != j]) == 1)
                        # (20)
                        for i in H:
                            sub_p.addConstr(quicksum([x[i, j] for j in H if i != j]) == 1)
                        # (21)
                        for i in H:
                            for j in H:
                                if i != j and j != 0:
                                    M = max(self.customers[i].time_window[1] - self.customers[j].time_window[0]
                                            + time_matrix[i][j] + self.customers[i].service_time, 0)
                                    sub_p.addConstr(w[i] + self.customers[i].service_time + time_matrix[i][j] - M * (1 - x[i, j]) <= w[j])
                        # 约束(22)(23)已包含在变量定义中

                        # 求解子问题，并根据求解情况增加最优割或可行割
                        time_limit = max(0, self.master_p._time_limit - (time.time() - self.master_p._start_time))
                        if not print_sub_log:
                            sub_p.setParam('OutputFlag', 0)
                        # sub_p.setParam('TimeLimit', time_limit)
                        sub_p.optimize()
                        if sub_p.Status == GRB.OPTIMAL:
                            # 增加optimality cut
                            opt_cost = sub_p.ObjVal
                            sum_variable_cost_ub += opt_cost
                            lazy_cut = {"lhs": self.sigma[v, vk], "relation": "ge",
                                        "rhs": opt_cost - quicksum([(1 - self.y[v, vk, i]) * 2 * max([cost_matrix[i][j] for j in H if i != j]) for i in H])}
                            lazy_cuts.append(lazy_cut)
                            # self.master_p.cbLazy(self.sigma[v, vk] >= opt_cost - quicksum([(1 - self.y[v, vk, i]) * 2 * max([cost_matrix[i][j] for j in H if i != j]) for i in H]),
                            #                      name="Cons(optimality cut)")
                            # 记录当前变量
                            for i in H:
                                best_w[v, vk, i] = w[i].x
                            for i, j in edges_of_H:
                                best_x[v, vk, i, j] = x[i, j].x
                        elif sub_p.Status == GRB.INFEASIBLE:
                            # 增加feasibility cut
                            sum_variable_cost_ub += float('inf')
                            lazy_cut = {"lhs": quicksum([self.y[v, vk, i] for i in H]), "relation": "le",
                                        "rhs": len(H) - 1}
                            lazy_cuts.append(lazy_cut)
                            # early_stop = True
                            # self.master_p.cbLazy(quicksum([self.y[v, vk, i] for i in H]) <= len(H) - 1, name="Cons(feasibility cut)")
                        elif sub_p.Status == GRB.TIME_LIMIT:
                            print("Sub problem optimization terminates because time limit reached.")
                            # 由于当前解的全局可行性尚未得到验证，不能将其作为可行解，这里直接把它割掉
                            self.master_p.cbLazy(quicksum([self.y[v, vk, i] for i in H]) <= len(H) - 1)
                            model.terminate()
                        else:
                            print("Sub problem (TSPTW) is neither optimal nor infeasible. Check the model!")
                            exit(-1)
                        sub_p.close()
                        # if early_stop:
                        #     break

            # print(sum_variable_cost - sum_variable_cost_ub)
            if not sum_variable_cost_ub <= sum_variable_cost + 1e-5:
                # 并不是全局可行解，将其cut掉
                # 将生成的cut作为lazy cut加入
                for lazy_cut in lazy_cuts:
                    if lazy_cut["relation"] == "le":
                        self.master_p.cbLazy(lazy_cut["lhs"] <= lazy_cut["rhs"])
                        # print("feasibility_cut")
                        self.master_p._feasibility_cuts += 1
                    elif lazy_cut["relation"] == "ge":
                        self.master_p.cbLazy(lazy_cut["lhs"] >= lazy_cut["rhs"])
                        # print("optimality_cut")
                        self.master_p._optimality_cuts += 1
                    else:
                        print("Something wrong with the lazy cuts. Check the model!")
                        exit(-1)
            else:
                # 是一个全局可行解，如果解的质量是当前最好的，记录对应的x和w
                if model.cbGet(GRB.Callback.MIPSOL_OBJ) < self.best_obj:
                    self.best_obj = model.cbGet(GRB.Callback.MIPSOL_OBJ)
                    self.x = best_x
                    # print("self.x更新！")
                    self.w = best_w
                    # sum_fixed_cost = sum([v.fixed_cost * self.y[v, vk, 0] for v in
                    #                       self.vehicles for vk in range(1, v.vehicle_num + 1)])
                    # sum_variable_cost = sum([self.sigma[v, vk] for v in self.vehicles for vk in
                    #                         range(1, v.vehicle_num + 1)])

                # 计算gap值
                # best_bound = model.cbGet(GRB.Callback.MIPSOL_OBJBND)
                # current_obj = model.cbGet(GRB.Callback.MIPSOL_OBJ)
                # gap = (current_obj - best_bound) / (1e-10 + abs(current_obj))
                # print(gap)

            # print("End solving subproblem")

    def __solve_without_bac(self, use_heuristic_dp, K, q, time_limit,
                            print_master_log, print_sub_log):
        if not print_master_log:
            self.master_p.setParam('OutputFlag', 0)
        # 使用logit benders来求解模型
        start_time = time.time()
        all_solved = False
        while (self.UB - self.LB) / self.UB > self.gap and time.time() - start_time < time_limit:
            # print(self.LB, self.UB)
            # print((self.UB - self.LB) / self.UB)
            all_solved = True
            # 清空上一轮的w和x的取值
            self.w = dict()
            self.x = dict()
            # 求解主问题
            self.master_p.optimize()
            # print("solve status: ", self.master_p.Status)
            # self.master_p.computeIIS()
            # # 打印IIS信息
            # print('Constraints in the IIS:')
            # for c in self.master_p.getConstrs():
            #     if c.IISConstr:
            #         print('%s' % c.constrName)
            #
            # print('Variables in the IIS:')
            # for v in self.master_p.getVars():
            #     if v.IISVar:
            #         print('%s' % v.varName)
            self.LB = self.master_p.ObjVal
            sum_fixed_cost = sum([v.fixed_cost * self.y[v, vk, 0].x for v in self.vehicles for vk in range(1, v.vehicle_num + 1)])
            sum_variable_cost_ub = 0
            for v in self.vehicles:
                cost_matrix = v.cost_matrix
                time_matrix = v.time_matrix
                for vk in range(1, v.vehicle_num + 1):
                    H = []
                    for cus in self.customers:
                        if self.y[v, vk, cus.no].x > 0.5:     # 当前顾客在由该车辆进行服务
                            H.append(cus.no)
                    if len(H) > 0:
                        edges_of_H = [(i, j) for i in H for j in H if i != j]
                        # 构建相应的TSPTW子问题
                        sub_p = Model("TSPTW")
                        # 创建子问题决策变量
                        w = {i: sub_p.addVar(vtype='C', name=f"w^({v.type_id},{vk})_{i}",
                                             lb=self.customers[i].time_window[0],
                                             ub=self.customers[i].time_window[1]) for i in H}
                        if self.x_of_master_p is not None:
                            # 如果是LNS调用，可能要求对应的x是固定的，则子问题应与之保持一致
                            x = {(i, j): sub_p.addVar(vtype='B', name=f"x_({i},{j})", lb=self.x_of_master_p[v, vk, i, j].lb) for i, j in edges_of_H}
                        else:
                            x = {(i, j): sub_p.addVar(vtype='B', name=f"x_({i},{j})") for i, j in edges_of_H}
                        # 设置子问题目标函数
                        # (18)
                        sub_p.setObjective(quicksum([cost_matrix[i][j] * x[i, j] for i, j in edges_of_H]))
                        # 设置子问题约束条件
                        # (19)
                        for j in H:
                            sub_p.addConstr(quicksum([x[i, j] for i in H if i != j]) == 1)
                        # (20)
                        for i in H:
                            sub_p.addConstr(quicksum([x[i, j] for j in H if i != j]) == 1)
                        # (21)
                        for i in H:
                            for j in H:
                                if i != j and j != 0:
                                    M = max(self.customers[i].time_window[1] - self.customers[j].time_window[0]
                                            + time_matrix[i][j] + self.customers[i].service_time, 0)
                                    sub_p.addConstr(w[i] + self.customers[i].service_time + time_matrix[i][j] - M * (1 - x[i, j]) <= w[j])
                        # 约束(22)(23)已包含在变量定义中

                        # 求解子问题，并根据求解情况增加最优割或可行割
                        if not print_sub_log:
                            sub_p.setParam('OutputFlag', 0)
                        sub_p.optimize()
                        if sub_p.Status == GRB.OPTIMAL:
                            # 增加optimality cut
                            opt_cost = sub_p.ObjVal
                            sum_variable_cost_ub += opt_cost
                            self.master_p.addConstr(self.sigma[v, vk] >= opt_cost - quicksum([(1 - self.y[v, vk, i]) * 2 * max([cost_matrix[i][j] for j in H if i != j]) for i in H]),
                                                    name="Cons(optimality cut)")
                            # 记录当前变量
                            for i in H:
                                self.w[v, vk, i] = w[i].x
                            for i, j in edges_of_H:
                                self.x[v, vk, i, j] = x[i, j].x
                        elif sub_p.Status == GRB.INFEASIBLE:
                            # 增加feasibility cut
                            sum_variable_cost_ub += float('inf')
                            self.master_p.addConstr(quicksum([self.y[v, vk, i] for i in H]) <= len(H) - 1, name="Cons(feasibility cut)")
                            all_solved = False
                        else:
                            print("Subproblem (TSPTW) is neither optimal nor infeasible. Check the model!")
                            exit(-1)
                        sub_p.close()

            self.UB = min(self.UB, sum_fixed_cost + sum_variable_cost_ub)

        if all_solved:
            for key in self.y:
                self.y[key] = self.y[key].x
            routes = self.construct_routes_from_solution()
            return self.master_p.ObjVal, routes
        else:
            return -1, None
