#import statsmodels.api as sm
#from statsmodels.stats.power import TTestPower
from .welford import WelfordVariance
from scipy import stats
from .generate_noise import generate_white_noise

class valid_test:
    def __init__(self, var_name = ""):
        self.roll_var = []
        self.var_name = var_name
        
    def mean_test(self, samples, pop_mean=0):
        self.mean_ttest = stats.ttest_1samp(
                    a = samples, 
                    popmean = pop_mean, 
                    alternative = 'two-sided'
                    ) 

    #def ttest_pwr(self, n_observation):
    #    pwr_test = TTestPower()
    #    self.mean_ttest_pwr = pwr_test.power(
    #        effect_size = 0.2, # trouver avec article internet
    #        nobs = n_observation,
    #        alpha = 0.05,
    #        alternative = 'two-sided' 
    #        )

    def update_welford(self, samples, window_size):
        window_size = int(window_size)
        roll_var = []
        wv = WelfordVariance()
        for i in range(len(samples)):
            wv.add_variable(samples[i])
            if i >= window_size-1:
                roll_var.append(wv.get_sample_variance())
                wv.remove_variable(samples[i-window_size+1])
        return roll_var

    def variance_test(self, samples,  window_size=5, normal_distrib=True):
        roll_var = self.update_welford(samples, window_size=window_size)
        self.roll_var = roll_var

        if normal_distrib:
            wn_var = self.update_welford(generate_white_noise(len(samples), 'gaussian'), window_size=window_size)
            self.var_stat, self.var_p = self.bartlett_test(roll_var, wn_var)

        else:
            wn_var = self.update_welford(generate_white_noise(len(samples), 'uniform'), window_size=window_size)
            self.var_stat, self.var_p =  self.levene_test(roll_var, wn_var)

    def levene_test(self, roll_var, wn_var):
        return stats.levene(roll_var, wn_var)

    def bartlett_test(self, roll_var, wn_var):
        return stats.bartlett(roll_var, wn_var)
            
    #def autocorrelation_test(self, samples):
    #    self.acf = sm.stats.diagnostic.acorr_ljungbox(
    #            samples, lags=None, return_df=True
    #        )
