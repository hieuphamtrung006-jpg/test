import numpy as np
import copy
import random
import networkx as nx

class Individual:
    def __init__(self, Ri, Si, wi, path):
        self.Ri = Ri    # Chỉ số đường đi trong danh sách K-shortest
        self.Si = Si    # Khe phổ bắt đầu
        self.wi = wi    # Số khe phổ cần 
        self.path = path # Danh sách các cạnh (Ai, Bi) của đường đi này


class GA_OPT:
    def __init__(self, graph_data, transceivers_list, matrix_demand, pop_size=80, generations=200, Gmax=1):
        # Chuyển đổi Matrix1 của Bảo sang đồ thị NetworkX
        self.graph_data = nx.Graph()
        for edge, info in graph_data.items():
            u, v = edge
            # info = {'dist': Ci, 'slots': Di}
            self.graph_data.add_edge(u, v, weight=info['dist'], slots=info['slots'])
            
        self.transceivers = transceivers_list
        self.demands = matrix_demand
        self.pop_size = pop_size
        self.generations = generations
        self.Gmax = Gmax
        self.K = 5 
        
        # Tiền xử lý: Chỉ gọi đúng 1 hàm này
        self.k_shortest_paths = {}
        self.precompute_k_shortest()
        
        self.population = self.get_initial_population()

    def precompute_k_shortest(self):
        """Dùng thư viện NetworkX để tìm K đường đi ngắn nhất"""
        for user, pop, _ in self.demands:
            if (user, pop) not in self.k_shortest_paths:
                try:
                    # Hàm này trả về một generator các đường đi ngắn nhất (thuật toán Yen)
                    generator = nx.shortest_simple_paths(self.graph_data, user, pop, weight='weight')
                    paths = []
                    for i, path in enumerate(generator):
                        if i >= self.K: break
                        # Chuyển đổi path [n1, n2, n3] thành danh sách cạnh [(n1, n2), (n2, n3)]
                        edges = [(path[j], path[j+1]) for j in range(len(path)-1)]
                        paths.append(edges)
                    self.k_shortest_paths[(user, pop)] = paths
                except nx.NetworkXNoPath:
                    self.k_shortest_paths[(user, pop)] = []

    def calculate_width(self, gbps, path_edges):
        """Tính wi dựa trên tổng khoảng cách của các cạnh"""
        total_dist = sum([self.graph_data[u][v]['weight'] for u, v in path_edges])
        # Logic: Đường dài thì hiệu suất thấp (cần nhiều khe hơn)
        efficiency = 20 if total_dist < 500 else 10
        return int(gbps / efficiency) + 1

    # khởi tạo tập cá thể đầu tiên
    def get_initial_population(self):
        population = []
        for _ in range(self.pop_size):
            individual_list = []
            for user, pop_node, gbps in self.demands:
                paths = self.k_shortest_paths[(user, pop_node)]
                if not paths: continue
                
                ri = random.randint(0, len(paths) - 1)
                selected_path = paths[ri]
                wi = self.calculate_width(gbps, selected_path)
                
                # Giả sử mỗi cạnh có tối đa 'slots' (Di) khác nhau, 
                # ta lấy giá trị nhỏ nhất làm giới hạn an toàn để random Si
                min_slots_on_path = min([self.graph_data[u][v]['slots'] for u, v in selected_path])
                si = random.randint(1, max(1, min_slots_on_path - wi))
                
                individual_list.append(Individual(ri, si, wi, selected_path))
            population.append(individual_list)
        return population

    # TÍNH FITNESS
    def calculate_fitness(self, individual):
        alpha = 0.7 # Trọng số trễ
        beta = 0.3  # Trọng số tắc nghẽn (1/wi)
        
        latency_score = 0
        congestion_score = 0
        
        # P1: Overlap Penalty 
        p1 = self.penalty_overlap(individual)
        
        # P2 & P3
        p2 = 0 # Vượt ngưỡng Si + wi > Di
        p3 = 0 # Transceiver capacity
        
        node_usage = {} # Cho P3

        for ind in individual:
            # Tính Latency và Congestion
            dist = sum([self.graph_data[u][v]['weight'] for u, v in ind.path])
            latency_score += dist
            congestion_score += (1.0 / ind.wi)
            
            # P2: Si + wi > Di trên từng cạnh
            for edge in ind.path:
                u, v = edge
                di = self.graph_data[u][v]['slots'] # Lấy Di từ Matrix1
                if ind.Si + ind.wi > di:
                    p2 += (ind.Si + ind.wi - di) * 1000000
                
                # Thu thập dữ liệu cho P3 (mỗi cạnh dùng 2 đầu nút)
                # Bước 2: Đưa dữ liệu vào (Điểm danh)
                # node_usage.get(u, 0) nghĩa là: lấy giá trị hiện tại của nút u, 
                # nếu chưa có thì mặc định là 0, sau đó cộng thêm 1.
                node_usage[u] = node_usage.get(u, 0) + 1
                node_usage[v] = node_usage.get(v, 0) + 1

        # P3: Kiểm tra Transceiver (Số lượng cổng cắm)
        for node_id, count in node_usage.items():
            limit = self.transceivers[node_id]
            if count > limit:
                p3 += (count - limit) * 500000

        return (alpha * latency_score + beta * congestion_score) + p1 + p2 + p3

    def penalty_overlap(self, individual):
        total_overlap_penalty = 0
        edge_usage = {}
        for user_id, ind in enumerate(individual):
            for edge in ind.path:
                if edge not in edge_usage: edge_usage[edge] = []
                edge_usage[edge].append(user_id)

        for edge, users in edge_usage.items():
            if len(users) < 2: continue
            
            spectrum_segments = []
            for u_id in users:
                ind = individual[u_id]
                spectrum_segments.append((ind.Si, ind.Si + ind.wi + self.Gmax))
            
            spectrum_segments.sort()
            for i in range(len(spectrum_segments) - 1):
                current_end = spectrum_segments[i][1]
                next_start = spectrum_segments[i+1][0]
                if current_end > next_start:
                    p = (current_end - next_start) * 1000000
                    total_overlap_penalty += p
        return total_overlap_penalty

    # tournament_selection
    def selection(self, tournament_size=7):
        select_indices = random.sample(range(self.pop_size), tournament_size)
        candidate = []
        for idx in select_indices:
            fit = self.calculate_fitness(self.population[idx])
            candidate.append((idx, fit))
        candidate.sort(key=lambda x: x[1])
        best_idx = candidate[0][0]
        second_idx = candidate[1][0]
        parent1 = copy.deepcopy(self.population[best_idx])
        parent2 = copy.deepcopy(self.population[second_idx])
        return parent1, parent2

    # crossover
    def crossover(self, parent1, parent2):
        child = []
        for i in range(len(parent1)):
            if random.random() < 0.5:
                child.append(parent1[i])
            else:
                child.append(parent2[i])
        return child

    # mutation
    def smart_mutate(self, individual, edge_usage):
        # Chỉ chọn ngẫu nhiên 1 cặp (Ri, Si) để đột biến như Bảo yêu cầu
        idx = random.randint(0, len(individual) - 1)
        prob = random.random()
        
        user, pop_node, gbps = self.demands[idx]
        
        if prob <= 0.02:
            # KIỂU 1: ĐỔI LÀN (Si)
            # Giữ nguyên path, tìm Si mới tốt hơn trên path cũ
            new_si = self.find_best_spectrum(individual[idx].path, individual[idx].wi, edge_usage)
            individual[idx].Si = new_si
            
        elif prob <= 0.04:
            # KIỂU 2: ĐỔI ĐƯỜNG (Ri)
            # Chọn 1 đường đi Ri mới ngẫu nhiên trong danh sách K-shortest
            new_ri = random.randint(0, len(self.k_shortest_paths[(user, pop_node)]) - 1)
            new_path = self.k_shortest_paths[(user, pop_node)][new_ri]
            
            # Sau khi đổi đường, tìm Si trống nhất trên đường mới này
            new_si = self.find_best_spectrum(new_path, individual[idx].wi, edge_usage)
            
            individual[idx].Ri = new_ri
            individual[idx].path = new_path
            individual[idx].Si = new_si
            
        # Nếu prob > 0.04: Không làm gì cả (Giữ nguyên gen tốt)
        return individual

    def find_best_spectrum(self, path, wi, edge_usage):
        """
        Hàm duyệt các cạnh trong tuyến đường và tìm Si trống nhất
        Sử dụng dữ liệu edge_usage có sẵn từ bước tính Fitness
        """
        # 1. Tạo mảng đánh dấu các khe bị chiếm (giả sử 400 slots)
        occupied = [False] * 401 
        
        for edge in path:
            if edge in edge_usage:
                for u_id in edge_usage[edge]:
                    # Đánh dấu các khe mà các User khác trên cạnh này đang dùng
                    # (Lấy Si từ cá thể mẫu trong quần thể để tham chiếu)
                    start = self.population[0][u_id].Si 
                    width = self.population[0][u_id].wi
                    for slot in range(start, start + width + self.Gmax):
                        if slot <= 400:
                            occupied[slot] = True
                            
        # 2. Tìm các khoảng trống (consecutive False)
        available_slots = []
        current_gap = 0
        start_idx = 1
        
        for i in range(1, 401):
            if not occupied[i]:
                current_gap += 1
            else:
                if current_gap >= wi:
                    available_slots.append((start_idx, current_gap))
                current_gap = 0
                start_idx = i + 1
                
        # 3. Trả về Si là bắt đầu của khoảng trống lớn nhất hoặc ngẫu nhiên trong các khoảng trống
        if available_slots:
            # Chọn Si từ khoảng trống nhỏ nhất (Min-fit)
            min_gap = min(available_slots, key=lambda x: x[1])
            return min_gap[0]
        
        # Nếu không tìm thấy chỗ trống hoàn hảo, trả về Si ngẫu nhiên (chấp nhận Penalty)
        return random.randint(1, 400 - wi)
    def get_edge_usage(self, individual):
        """
        Hàm hỗ trợ lấy dữ liệu sử dụng cạnh của một cá thể cụ thể
        để truyền vào hàm smart_mutate
        """
        edge_usage = {}
        for user_id, ind in enumerate(individual):
            for edge in ind.path:
                if edge not in edge_usage:
                    edge_usage[edge] = []
                edge_usage[edge].append(user_id)
        return edge_usage

    def run_ga(self):
        """
        Hàm thực thi chính của thuật toán di truyền
        """
        print("--- Bắt đầu quá trình tiến hóa GA ---")
        
        for gen in range(self.generations):
            # 1. Sắp xếp quần thể hiện tại theo Fitness (Thấp là tốt)
            self.population.sort(key=lambda ind: self.calculate_fitness(ind))
            
            # Lưu lại anh tốt nhất để theo dõi
            best_ind = self.population[0]
            best_fit = self.calculate_fitness(best_ind)
            
            # 2. Tạo quần thể mới (New Population)
            new_population = []
            
            # Chiến lược Elitism: Giữ lại cá thể tốt nhất thế hệ trước
            new_population.append(copy.deepcopy(best_ind))
            
            # 3. Lấp đầy quần thể mới bằng Selection + Crossover + Mutation
            while len(new_population) < self.pop_size:
                # Chọn lọc (Tournament Selection Top 2)
                p1, p2 = self.selection(tournament_size=7)
                
                # Lai ghép (Crossover) tạo ra 1 con
                child = self.crossover(p1, p2)
                
                # Đột biến (Smart Mutation)
                # Tỷ lệ đột biến được kiểm soát bên trong hàm smart_mutate của bạn
                current_edge_usage = self.get_edge_usage(child)
                child = self.smart_mutate(child, current_edge_usage)
                
                new_population.append(child)
            
            # 4. Cập nhật quần thể cũ bằng quần thể mới
            self.population = new_population
            
            # In kết quả theo dõi mỗi thế hệ
            if gen % 1 == 0:
                print(f"Thế hệ {gen}: Fitness tốt nhất = {best_fit}")

        # Kết thúc: Sắp xếp lần cuối và trả về kết quả tốt nhất
        self.population.sort(key=lambda ind: self.calculate_fitness(ind))
        print("--- Hoàn thành tối ưu ---")
        return self.population[0]

if __name__ == "__main__":

# đưa data vào để chạy
        
    
    

