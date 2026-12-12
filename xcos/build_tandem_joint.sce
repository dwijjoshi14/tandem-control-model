// build_tandem_joint.sce
//
// Builds the Xcos block diagram of the tandem joint: the dq plant and the
// position, velocity and current loops, with the constants from
// params/joint.json. Runs it with the Xcos solver and writes the response to
// data/xcos_step.csv.
//
// Day 4 adds two blocks the loops did not have: one control window of transport
// delay on the commanded dq voltage, as a clocked 1/z, and the back EMF and
// cross coupling feed forward, which is the same three terms the twin's firmware
// adds and the same function model/control.py runs.
//
// Day 5 builds the diagram twice, from the same block list: once on the gains
// the design formula gives and once on the gains the twin's firmware
// commissions. The second one is not a copy of the first with a note in the
// text; it is the same diagram with four numbers changed, so the two step
// responses in data/xcos_step.csv and data/xcos_step_twin.csv differ only by
// the gains.
//
// This runs without a display. It uses the Scilab 6.1 command line build, which
// has the solver and the block libraries but not the diagram editor. The
// diagram is saved in Xcos's own HDF5 container (tandem_joint.sod), which
// load(path, 'scs_m') reads back.
//
// usage:
//   scilab-cli -f xcos/build_tandem_joint.sce -quit
//
// Nothing here has been measured on hardware.

loadXcosLibs();

// ---------------------------------------------------------------- parameters
// JointParams values, copied from params/joint.json. tests/test_xcos.py reads
// them out of this file and compares them with the parameter set, so a copy that
// drifts fails a test.
P_POLES = 7;
R_PHASE = 0.291;          // ohm, phase
L_PHASE = 2.56e-4;        // H, phase
LAMBDA = 0.00439;         // Wb, peak phase linkage
KT = 0.0461;              // N m / A
INERTIA = 2.3e-6;         // kg m^2
VISCOUS = 1e-5;           // N m s/rad
BUS_V = 36.0;

// Rates and design targets, from params/joint.json and model/control.py
T_POS = 1e-3;             // s, position loop period
T_VEL = 5e-4;             // s, velocity loop period
T_CUR = 5e-5;             // s, current loop period
T_LOG = 5e-3;             // s, the CSV grid
T_DELAY = 5e-5;           // s, one control window, twin docs/spec.md timing
WC = 2 * %pi * 1500;      // rad/s, current loop target
WV = 2 * %pi * 40;        // rad/s, velocity loop target
ZETA = 0.8;               // position loop damping

// CascadeGains.from_design, the same four lines as model/control.py
KP_CUR = L_PHASE * WC;
KI_CUR = R_PHASE * WC;
KP_VEL = INERTIA * WV / KT;
KI_VEL = VISCOUS * WV / KT;
KP_POS = WV / (4 * ZETA^2);

// CascadeGains.from_twin, the gains firmware/src/firmware.c commissions.
// tests/test_xcos.py compares these four numbers with model/control.py.
TWIN_KP_CUR = 1.61;       // V/A
TWIN_KI_CUR = 1830.0;     // V/(A s)
TWIN_KP_VEL = 0.0313;     // A/(rad/s)
TWIN_KI_VEL = 2.95;       // A/rad
TWIN_KP_POS = 157.0;      // 1/s

// The two runs. One block list, built in a loop, so a change to the diagram
// cannot reach one gain set and miss the other.
VARIANT = ["design", "twin"];
G_KP_CUR = [KP_CUR, TWIN_KP_CUR];
G_KI_CUR = [KI_CUR, TWIN_KI_CUR];
G_KP_VEL = [KP_VEL, TWIN_KP_VEL];
G_KI_VEL = [KI_VEL, TWIN_KI_VEL];
G_KP_POS = [KP_POS, TWIN_KP_POS];

TF = 0.6;                 // s, simulated time
STEP = 0.2;               // rad, position reference

// ------------------------------------------------------------------- helpers
function blk = mk(name)
  blk = evstr(name + "(" + ascii(39) + "define" + ascii(39) + ")");
endfunction

function blk = at(blk, x, y)
  blk.graphics.orig = [x y];
endfunction

function [objs, i] = add(objs, blk)
  objs($ + 1) = blk;
  i = size(objs);
endfunction

function lnk = lk(f, t, typ)
  lnk = scicos_link();
  lnk.from = f;
  lnk.to = t;
  if typ == 1 then
    lnk.ct = [1, 1];
  else
    lnk.ct = [5, -1];     // event link, the type Xcos 6.1 writes
  end
  lnk.xx = [0; 1];
  lnk.yy = [0; 0];
endfunction

// One clock output can feed one link, so a fan out needs CLKSPLIT_f blocks.
// This chains them: consumer k on output 1, the rest of the chain on output 2.
function objs = fan(objs, src, srcport, dests)
  n = size(dests, 1);
  for k = 1:n - 1
    [objs, spi] = add(objs, mk('CLKSPLIT_f'));
    objs($ + 1) = lk([src, srcport], [spi, 1], 2);
    objs($ + 1) = lk([spi, 1], [dests(k, 1), dests(k, 2)], 2);
    src = spi;
    srcport = 2;
  end
  objs($ + 1) = lk([src, srcport], [dests(n, 1), dests(n, 2)], 2);
endfunction

function b = cst(v, x, y)
  b = mk('CONST_m');
  b.model.rpar = v;
  b.model.opar = list(v);
  b.graphics.exprs = sci2exp(v);
  b = at(b, x, y);
endfunction

function b = gain(g, x, y)
  b = mk('GAINBLK_f');
  b.model.rpar = g;
  b.graphics.exprs = sci2exp(g);
  b = at(b, x, y);
endfunction

function b = sumn(signs, x, y)
  b = mk('SUMMATION');
  b.model.in = -ones(size(signs, '*'), 1);
  b.model.ipar = matrix(signs, -1, 1);
  b.graphics.exprs = sci2exp(matrix(signs, -1, 1));
  b = at(b, x, y);
endfunction

function b = prod2(x, y)
  b = mk('PRODUCT');
  b.model.ipar = [1; 1];
  b.model.rpar = 1;
  b.graphics.exprs = ["[1;1]"; "1"];
  b = at(b, x, y);
endfunction

function b = integ(x, y)
  b = mk('INTEGRAL_f');
  b.model.state = 0;
  b.graphics.exprs = "0";
  b = at(b, x, y);
endfunction

// A discrete PI, written as the z transfer function the Python block runs:
//   y[k] = y[k-1] + (kp + ki dt) e[k] - kp e[k-1]
//   H(z) = ((kp + ki dt) z - kp) / (z - 1)
// DLR holds the state space form [A; B; C; D] in rpar and is clocked.
function b = dpi(kp, ki, dt, x, y)
  num = poly([-kp, kp + ki*dt], 'z', 'coeff');
  den = poly([-1, 1], 'z', 'coeff');
  H = cont_frm(num, den);
  A = H(2); B = H(3); C = H(4); D = H(5);
  b = mk('DLR');
  b.model.rpar = [A(:); B(:); C(:); D(:)];
  b.model.dstate = zeros(size(A, 1), 1);
  b.model.dep_ut = [%t %f];
  b.graphics.exprs = [sci2exp(num); sci2exp(den)];
  b = at(b, x, y);
endfunction

// One control window of delay, H(z) = 1/z. Clocked at the current loop rate,
// so the voltage the loop computes at one tick is the voltage the bridge applies
// at the next, which is the mean of the twin's 25 to 75 us sample to actuation.
function b = dunit(x, y)
  num = poly(1, 'z', 'coeff');
  den = poly([0, 1], 'z', 'coeff');
  H = cont_frm(num, den);
  A = H(2); B = H(3); C = H(4); D = H(5);
  b = mk('DLR');
  b.model.rpar = [A(:); B(:); C(:); D(:)];
  b.model.dstate = zeros(size(A, 1), 1);
  b.model.dep_ut = [%t %f];
  b.graphics.exprs = [sci2exp(num); sci2exp(den)];
  b = at(b, x, y);
endfunction

// A discrete proportional gain, H(z) = kp.
function b = dgain(kp, x, y)
  num = poly(kp, 'z', 'coeff');
  den = poly(1, 'z', 'coeff');
  H = cont_frm(num, den);
  A = H(2); B = H(3); C = H(4); D = H(5);
  b = mk('DLR');
  b.model.rpar = [A(:); B(:); C(:); D(:)];
  b.model.dstate = zeros(size(A, 1), 1);
  b.model.dep_ut = [%t %f];
  b.graphics.exprs = [sci2exp(num); sci2exp(den)];
  b = at(b, x, y);
endfunction

function b = sclk(period, x, y)
  b = mk('SampleCLK');
  b.model.rpar = [period; 0];
  b.graphics.exprs = [sci2exp(period); "0"];
  b = at(b, x, y);
endfunction

function b = tows(name, n, x, y)
  b = mk('TOWS_c');
  b.graphics.exprs = [sci2exp(n); name; "0"];
  b.model.ipar(1) = n;
  b = at(b, x, y);
endfunction

xcosdir = get_absolute_file_path('build_tandem_joint.sce');
root = xcosdir + '..' + filesep();

// ------------------------------------------------------------------ one run
// The block list is inside the loop because Xcos writes the logged variables
// (theta, omega, iq, vq) into the caller's scope under the names the TOWS
// blocks carry, and the second run must replace them, not append to them.
for v = 1:size(VARIANT, '*')
  tag = VARIANT(v);
  kp_cur = G_KP_CUR(v);
  ki_cur = G_KI_CUR(v);
  kp_vel = G_KP_VEL(v);
  ki_vel = G_KI_VEL(v);
  kp_pos = G_KP_POS(v);

  objs = list();
  B = struct();

  [objs, B.ref]   = add(objs, cst(STEP, 60, 200));       // position reference, rad
  [objs, B.zero]  = add(objs, cst(0, 60, 320));          // id reference, A
  [objs, B.e_pos] = add(objs, sumn([1, -1], 200, 200));  // reference - theta
  [objs, B.p_pos] = add(objs, dgain(kp_pos, 340, 200));  // position loop, 1 kHz
  [objs, B.e_vel] = add(objs, sumn([1, -1], 480, 200));  // speed reference - speed
  [objs, B.p_vel] = add(objs, dpi(kp_vel, ki_vel, T_VEL, 620, 200)); // 2 kHz
  [objs, B.e_iq]  = add(objs, sumn([1, -1], 760, 180));  // iq reference - iq
  [objs, B.e_id]  = add(objs, sumn([1, -1], 760, 320));  // 0 - id
  [objs, B.p_iq]  = add(objs, dpi(kp_cur, ki_cur, T_CUR, 900, 180)); // vq, 20 kHz
  [objs, B.p_id]  = add(objs, dpi(kp_cur, ki_cur, T_CUR, 900, 320)); // vd, 20 kHz

  // Feed forward: vd needs -L we iq and vq needs +L we id + lambda we, which are
  // the negatives of the terms the plant's own sums carry.
  [objs, B.s_ffd] = add(objs, gain(-1, 1040, 440));       // -L we iq
  [objs, B.s_ffq] = add(objs, sumn([1, 1], 1040, 640));  // +L we id + lambda we
  [objs, B.s_vd]  = add(objs, sumn([1, 1], 1140, 380));  // PI d + feed forward
  [objs, B.s_vq]  = add(objs, sumn([1, 1], 1140, 520));  // PI q + feed forward
  [objs, B.dz_d]  = add(objs, dunit(1260, 380));         // one window of delay, 20 kHz
  [objs, B.dz_q]  = add(objs, dunit(1260, 520));

  // Plant, continuous in the rotor frame.
  [objs, B.p_we]   = add(objs, gain(P_POLES, 820, 520));  // omega -> omega_e
  [objs, B.mq]     = add(objs, prod2(960, 460));          // omega_e * iq
  [objs, B.md]     = add(objs, prod2(960, 540));          // omega_e * id
  [objs, B.g_lq]   = add(objs, gain(L_PHASE, 1080, 460)); // L omega_e iq
  [objs, B.g_ld]   = add(objs, gain(L_PHASE, 1080, 540)); // L omega_e id
  [objs, B.g_lam]  = add(objs, gain(LAMBDA, 1080, 620));  // lambda omega_e
  [objs, B.g_rd]   = add(objs, gain(R_PHASE, 1080, 300)); // R id
  [objs, B.g_rq]   = add(objs, gain(R_PHASE, 1080, 380)); // R iq
  [objs, B.s_d]    = add(objs, sumn([1, -1, 1], 1220, 380));        // vd - R id + L we iq
  [objs, B.s_q]    = add(objs, sumn([1, -1, -1, -1], 1220, 540));   // vq - R iq - L we id - lam we
  [objs, B.g_d]    = add(objs, gain(1 / L_PHASE, 1340, 380));
  [objs, B.g_q]    = add(objs, gain(1 / L_PHASE, 1340, 540));
  [objs, B.i_d]    = add(objs, integ(1440, 380));         // id
  [objs, B.i_q]    = add(objs, integ(1440, 540));         // iq
  [objs, B.g_kt]   = add(objs, gain(KT, 1340, 700));      // torque
  [objs, B.g_b]    = add(objs, gain(VISCOUS, 1340, 780)); // drag
  [objs, B.s_t]    = add(objs, sumn([1, -1], 1480, 740)); // torque - drag
  [objs, B.g_j]    = add(objs, gain(1 / INERTIA, 1600, 740));
  [objs, B.i_w]    = add(objs, integ(1720, 740));         // omega
  [objs, B.i_th]   = add(objs, integ(1860, 740));         // theta

  // Logs, on one slow clock so the CSV stays small and lines up with the Python
  // run. The comparison puts both traces on this grid before it compares.
  [objs, B.l_th]  = add(objs, tows('theta', 200, 2000, 640));
  [objs, B.l_w]   = add(objs, tows('omega', 200, 2000, 720));
  [objs, B.l_iq]  = add(objs, tows('iq', 200, 2000, 800));
  [objs, B.l_vq]  = add(objs, tows('vq', 200, 2000, 880));

  // Clocks
  [objs, B.clk1]  = add(objs, sclk(T_POS, 60, 900));
  [objs, B.clk2]  = add(objs, sclk(T_VEL, 340, 900));
  [objs, B.clk3]  = add(objs, sclk(T_CUR, 620, 900));
  [objs, B.clk4]  = add(objs, sclk(T_LOG, 900, 900));

  // ------------------------------------------------------------------ wires
  objs($ + 1) = lk([B.ref, 1], [B.e_pos, 1], 1);
  objs($ + 1) = lk([B.i_th, 1], [B.e_pos, 2], 1);
  objs($ + 1) = lk([B.e_pos, 1], [B.p_pos, 1], 1);
  objs($ + 1) = lk([B.p_pos, 1], [B.e_vel, 1], 1);
  objs($ + 1) = lk([B.i_w, 1], [B.e_vel, 2], 1);
  objs($ + 1) = lk([B.e_vel, 1], [B.p_vel, 1], 1);
  objs($ + 1) = lk([B.p_vel, 1], [B.e_iq, 1], 1);
  objs($ + 1) = lk([B.i_q, 1], [B.e_iq, 2], 1);
  objs($ + 1) = lk([B.zero, 1], [B.e_id, 1], 1);
  objs($ + 1) = lk([B.i_d, 1], [B.e_id, 2], 1);
  objs($ + 1) = lk([B.e_iq, 1], [B.p_iq, 1], 1);
  objs($ + 1) = lk([B.e_id, 1], [B.p_id, 1], 1);

  // controller output, feed forward, delay
  objs($ + 1) = lk([B.p_id, 1], [B.s_vd, 1], 1);
  objs($ + 1) = lk([B.s_ffd, 1], [B.s_vd, 2], 1);
  objs($ + 1) = lk([B.p_iq, 1], [B.s_vq, 1], 1);
  objs($ + 1) = lk([B.s_ffq, 1], [B.s_vq, 2], 1);
  objs($ + 1) = lk([B.s_vd, 1], [B.dz_d, 1], 1);
  objs($ + 1) = lk([B.s_vq, 1], [B.dz_q, 1], 1);
  objs($ + 1) = lk([B.g_lq, 1], [B.s_ffd, 1], 1);
  objs($ + 1) = lk([B.g_ld, 1], [B.s_ffq, 1], 1);
  objs($ + 1) = lk([B.g_lam, 1], [B.s_ffq, 2], 1);

  // d axis current
  objs($ + 1) = lk([B.dz_d, 1], [B.s_d, 1], 1);
  objs($ + 1) = lk([B.g_rd, 1], [B.s_d, 2], 1);
  objs($ + 1) = lk([B.g_lq, 1], [B.s_d, 3], 1);
  objs($ + 1) = lk([B.s_d, 1], [B.g_d, 1], 1);
  objs($ + 1) = lk([B.g_d, 1], [B.i_d, 1], 1);

  // q axis current, with the back EMF term
  objs($ + 1) = lk([B.dz_q, 1], [B.s_q, 1], 1);
  objs($ + 1) = lk([B.g_rq, 1], [B.s_q, 2], 1);
  objs($ + 1) = lk([B.g_ld, 1], [B.s_q, 3], 1);
  objs($ + 1) = lk([B.g_lam, 1], [B.s_q, 4], 1);
  objs($ + 1) = lk([B.s_q, 1], [B.g_q, 1], 1);
  objs($ + 1) = lk([B.g_q, 1], [B.i_q, 1], 1);

  // mechanical side
  objs($ + 1) = lk([B.i_q, 1], [B.g_kt, 1], 1);
  objs($ + 1) = lk([B.g_kt, 1], [B.s_t, 1], 1);
  objs($ + 1) = lk([B.i_w, 1], [B.g_b, 1], 1);
  objs($ + 1) = lk([B.g_b, 1], [B.s_t, 2], 1);
  objs($ + 1) = lk([B.s_t, 1], [B.g_j, 1], 1);
  objs($ + 1) = lk([B.g_j, 1], [B.i_w, 1], 1);
  objs($ + 1) = lk([B.i_w, 1], [B.i_th, 1], 1);

  // rotor frame
  objs($ + 1) = lk([B.i_w, 1], [B.p_we, 1], 1);
  objs($ + 1) = lk([B.p_we, 1], [B.mq, 1], 1);
  objs($ + 1) = lk([B.i_q, 1], [B.mq, 2], 1);
  objs($ + 1) = lk([B.p_we, 1], [B.md, 1], 1);
  objs($ + 1) = lk([B.i_d, 1], [B.md, 2], 1);
  objs($ + 1) = lk([B.mq, 1], [B.g_lq, 1], 1);
  objs($ + 1) = lk([B.md, 1], [B.g_ld, 1], 1);
  objs($ + 1) = lk([B.p_we, 1], [B.g_lam, 1], 1);
  objs($ + 1) = lk([B.i_d, 1], [B.g_rd, 1], 1);
  objs($ + 1) = lk([B.i_q, 1], [B.g_rq, 1], 1);

  // logs
  objs($ + 1) = lk([B.i_th, 1], [B.l_th, 1], 1);
  objs($ + 1) = lk([B.i_w, 1], [B.l_w, 1], 1);
  objs($ + 1) = lk([B.i_q, 1], [B.l_iq, 1], 1);
  objs($ + 1) = lk([B.dz_q, 1], [B.l_vq, 1], 1);   // the voltage the plant is given

  // clocks
  objs = fan(objs, B.clk1, 1, [B.p_pos, 1]);
  objs = fan(objs, B.clk2, 1, [B.p_vel, 1]);
  objs = fan(objs, B.clk3, 1, [B.p_iq, 1; B.p_id, 1; B.dz_d, 1; B.dz_q, 1]);
  objs = fan(objs, B.clk4, 1, [B.l_th, 1; B.l_w, 1; B.l_iq, 1; B.l_vq, 1]);

  // ------------------------------------------------------------------ build
  scs_m = scicos_diagram();
  scs_m.objs = objs;
  scs_m.props.title = 'tandem joint, dq plant and three loops, ' + tag + ' gains';
  scs_m.props.tf = TF;
  // tol(4) is the maximum step. The plant runs on the same 1 us step as
  // model/plant.py, so the two can be compared without arguing about the solver.
  scs_m.props.tol = [1e-6, 1e-6, 1e-10, 1e-6, 0, 1, 0];

  nblk = 0;
  nlnk = 0;
  for i = 1:size(objs)
    if typeof(objs(i)) == 'Link' then
      nlnk = nlnk + 1;
    else
      nblk = nblk + 1;
    end
  end

  if tag == 'design' then
    sodname = 'tandem_joint.sod';
    csvname = 'xcos_step.csv';
  else
    sodname = 'tandem_joint_' + tag + '.sod';
    csvname = 'xcos_step_' + tag + '.csv';
  end

  printf('\n[%s gains] %d blocks, %d links\n', tag, nblk, nlnk);
  printf('[%s gains] position %.4f 1/s, velocity %.6f A/(rad/s) %.6f A/rad\n', ..
         tag, kp_pos, kp_vel, ki_vel);
  printf('[%s gains] current %.4f V/A, %.1f V/(A s)\n', tag, kp_cur, ki_cur);
  printf('[%s gains] transport delay %.1f us, feed forward on\n', tag, T_DELAY * 1e6);

  // ---------------------------------------------------------------- save
  sodfile = xcosdir + sodname;
  save(sodfile, 'scs_m');
  clear scs_m
  load(sodfile, 'scs_m');
  printf('[%s gains] saved and reloaded %s: %d objects\n', tag, sodname, size(scs_m.objs));

  // -------------------------------------------------------------- run it
  Info = scicos_simulate(scs_m, list(), 'nw');
  printf('[%s gains] simulated %s s\n', tag, sci2exp(scs_m.props.tf));

  // ------------------------------------------------------------- to CSV
  t = theta.time(:);
  rows = [t, theta.values(:), omega.values(:), iq.values(:), vq.values(:)];
  fd = mopen(root + 'data' + filesep() + csvname, 'wt');
  mfprintf(fd, 'time_s,theta_rad,omega_rad_s,iq_a,vq_v\n');
  for i = 1:size(rows, 1)
    mfprintf(fd, '%.9e,%.9e,%.9e,%.9e,%.9e\n', rows(i, 1), rows(i, 2), rows(i, 3), rows(i, 4), rows(i, 5));
  end
  mclose(fd);
  printf('[%s gains] wrote %d rows of data/%s\n', tag, size(rows, 1), csvname);

  // ----------------------------------------------------------- a look at it
  final = theta.values($);
  peak = max(theta.values);
  band = 0.02 * STEP;
  outside = t(abs(theta.values - STEP) > band);
  settled = 0;
  if outside <> [] then
    settled = max(outside);
  end
  printf('[%s gains] final position %.6f rad, error %.2e rad\n', tag, final, STEP - final);
  printf('[%s gains] overshoot %.2f percent, settled to 2 percent at %.1f ms\n', ..
         tag, (peak - STEP) / STEP * 100, settled * 1e3);
  printf('[%s gains] peak iq %.4f A, peak vq %.4f V\n', tag, ..
         max(abs(iq.values)), max(abs(vq.values)));
end
