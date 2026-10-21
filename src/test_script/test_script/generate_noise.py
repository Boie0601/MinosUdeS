import numpy as np



def generate_white_noise(num_samples, mode = "gaussian", seed=17):
    rng = np.random.default_rng(seed)
    mean = 0
    std = 1
    if mode == 'gaussian':
        #samples = np.random.normal(loc=mean, scale=std, size=num_samples)
        samples = rng.standard_normal(size=num_samples)
    elif mode == 'uniform':
        #samples = np.random.uniform(low=-1.0, high=1.0, size=num_samples) 
        samples = rng.uniform(low=-1.0, high=1.0, size=num_samples) 
    else:
        smaples = np.random.randn(num_samples)
    return samples

def generate_pink_noise(num_samples, dt=1.0, seed=17):
    # 1. Générer du bruit blanc
    white = generate_white_noise(num_samples, 'gaussian', seed)
    
    # 2. Transformation de Fourier
    f = np.fft.rfftfreq(num_samples, dt)
    # Éviter la division par zéro sur la composante continue (f = 0)
    f[0] = 1.0  
    
    # 3. Filtrer avec une densité spectrale de 1/sqrt(f) pour obtenir 1/f en puissance
    s = 1.0 / np.sqrt(f)
    s = s / np.sqrt(np.mean(s**2))
    
    white_fft = np.fft.rfft(white)
    pink_fft = white_fft * s
    
    # 4. Retour au domaine temporel
    pink_noise = np.fft.irfft(pink_fft, n=num_samples)
    return pink_noise