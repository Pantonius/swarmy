class FlockingController(Actuation):
    def __init__(self, rs=10.0, ra=25.0, rc=25.0, ws=1.0, wa=1.0, wc=1.0, v0=1.0):
        self.rs = rs
        self.ra = ra
        self.rc = rc
        self.ws = ws
        self.wa = wa
        self.wc = wc
        self.v0 = v0
    
    def step(self, agent, neighbors, dt):
        pos_i = np.array(agent.position)
        vel_i = np.array(agent.velocity)

        sep = np.zeros(2)
        ali = np.zeros(2)
        coh = np.zeros(2)

        n_align = 0
        n_coh = 0

        for n in neighbors:
            pos_j = np.array(n.position)
            vel_j = np.array(n.velocity)

            d = pos_j - pos_i
            dist = np.linalg.norm(d)
            if dist == 0:
                continue

            # seperation: push away from very close neighbors
            if dist < self.rs:
                sep -= d / (dist**2)
            
            # alignment: use neighbors within ra
            if dist < self.ra:
                ali += vel_j
                n_align += 1
            
            # cohesion: use neighbors within rc
            if dist < self.rc:
                coh += pos_j
                n_coh += 1
        
        if n_align > 0:
            ali = ali / n_align - vel_i
        if n_coh > 0:
            center = coh / n_coh
            coh = center - pos_i
    
    if n_align > 0:
        ali = ali / n_align - vel_i
    if n_coh > 0:
        center = coh / n_coh
        coh = center - pos_i
    
    v_des = (self.ws * sep + self.wa * ali + self.wc * coh)

    if np.linalg.norm(v_des) < 1e-6:
        v_des = vel_i
    
    v_des = v_des / np.linalg.norm(v_des) * self.v0

    agent.velocity = v_des
    agent.position = pos_i + v_des * dt

def compute_order_parameter(velocities) :
    # velocities : array of shape (N , 2)
    v_norm = np . linalg . norm ( velocities , axis =1 , keepdims = True )
    v_hat = velocities / v_norm
    mean_vec = v_hat . mean ( axis =0)
    return np . linalg . norm ( mean_vec )

def add_heading_noise ( velocities , eta ) :
    # eta is the noise strength
    angles = np . arctan2 ( velocities [: ,1] , velocities [: ,0])
    noise = np . random . uniform ( - eta /2.0 , eta /2.0 , size = len ( angles ) )
    angles = angles + noise
    speed = np . linalg . norm ( velocities , axis =1)
    vx = speed * np . cos ( angles )
    vy = speed * np . sin ( angles )
    return np . vstack (( vx , vy ) ) . T