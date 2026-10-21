class WelfordVariance:
    def __init__(self):   # Comparison to ShiftDataVariance:
        self.mean = 0.0   # = K + Ex / n
        self.count = 0    # = n
        self.M2 = 0.0     # = Ex2 - (Ex)^2 / n

    def add_variable(self, x: float):
        self.count += 1
        old_mean = self.mean
        self.mean += (x - self.mean) / self.count
        self.M2 += (x - old_mean) * (x - self.mean)

    def remove_variable(self, x: float):
        self.count -= 1
        new_mean = self.mean
        self.mean -= (x - self.mean) / self.count
        self.M2 -= (x - new_mean) * (x - self.mean)
        
    def get_mean(self) -> float:
        return self.mean

    def get_variance(self) -> float:
        return self.M2 / self.count
    
    def get_sample_variance(self) -> float:
        return self.M2 / (self.count - 1)