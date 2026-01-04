from obj.Instance import HVRPTWInstance
from obj.Customer import Customer
from obj.Vehicle import Vehicle


def construct_conflict_graph(customers: list[Customer], vehicle: Vehicle):
    # 这里使用了比较简单的conflict graph构建方法，没有用probing算法
    conflict_lists = [[] for _ in range(len(customers))]
    time_matrix = vehicle.time_matrix
    for i in range(1, len(customers)):
        cus1 = customers[i]
        for j in range(i + 1, len(customers)):
            cus2 = customers[j]
            if cus1.demand + cus2.demand > vehicle.capacity:
                conflict_lists[i].append(j)
                conflict_lists[j].append(i)
            elif (cus1.time_window[0] + cus1.service_time +
                  time_matrix[cus1.no][cus2.no] > cus2.time_window[1]) and \
                    (cus2.time_window[0] + cus2.service_time +
                     time_matrix[cus2.no][cus1.no] > cus1.time_window[1]):
                conflict_lists[i].append(j)
                conflict_lists[j].append(i)

    return conflict_lists


def get_cliques(conflict_lists):
    def bron_kerbosch(clique, candidates, excluded, cliques):
        '''Bron–Kerbosch algorithm with pivot'''
        def pick_random(s):
            if s:
                elem = s.pop()
                s.add(elem)
                return elem

        if not candidates and not excluded:
            if len(clique) >= 2:
                cliques.append(clique)
            return []

        pivot = pick_random(candidates) or pick_random(excluded)
        for v in list(candidates.difference(conflict_lists[pivot])):
            new_candidates = candidates.intersection(conflict_lists[v])
            new_excluded = excluded.intersection(conflict_lists[v])
            bron_kerbosch(clique + [v], new_candidates, new_excluded, cliques)
            candidates.remove(v)
            excluded.add(v)
        return cliques

    nodes = set(range(1, len(conflict_lists)))
    return bron_kerbosch([], set(nodes), set(), [])


class ConflictGraph:

    def __init__(self, instance: HVRPTWInstance):
        # 使用邻接表的方式存储conflict graph
        customers = instance.customers
        vehicles = instance.vehicles
        self.conflict_lists_of_vehicle = dict()
        self.cliques = dict()
        for vehicle in vehicles:
            conflict_lists = construct_conflict_graph(customers, vehicle)
            self.conflict_lists_of_vehicle[vehicle.type_id] = conflict_lists
            self.cliques[vehicle.type_id] = get_cliques(conflict_lists)

    def __str__(self):
        s = ""
        for vehicle_type_id in self.conflict_lists_of_vehicle:
            s += f"vehicle.type_id = {vehicle_type_id}\n"
            s += "conflict_lists:\n"
            conflict_lists = self.conflict_lists_of_vehicle[vehicle_type_id]
            for i in range(len(conflict_lists)):
                s += f"{i}:\t" + ' '.join([str(item) for item in conflict_lists[i]])
                s += "\n"
            s += f"cliques: {self.cliques}"
            s += "\n"
        return s
