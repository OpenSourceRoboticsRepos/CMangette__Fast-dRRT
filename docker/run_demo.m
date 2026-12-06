% Headless Octave demo for Fast-dRRT (IROS 2020).
% 1) loads the bundled 12-vehicle intersection roadmaps (Local Controller/PRM_V6.mat)
% 2) rebuilds the swept-vehicle polygons (MATLAB polyshape objects cannot be
%    deserialised by Octave) from the stored path samples
% 3) runs the composite planner (fast_dRRT = paper method, dRRT_Star = baseline)
% 4) checks goals and, per composite step, that the swept volumes are disjoint
%    (PASS criterion), then runs the paper's trajectory generation
%    (Target_Velocities) and reports sampled footprint overlaps every 10 ms.
% Env: PLANNER (fast_dRRT|dRRT_Star), NROBOTS (1..12), SEED, MAXTIME (s)
warning('off','all');
repo = getenv('REPO'); if isempty(repo), repo = '/repo'; end
addpath(fullfile(repo,'docker','octave_shim'));
addpath(fullfile(repo,'Central Planner'));
addpath(fullfile(repo,'Local Controller'));
planner = getenv('PLANNER'); if isempty(planner), planner = 'fast_dRRT'; end
R = str2double(getenv('NROBOTS')); if isnan(R), R = 12; end
seed = str2double(getenv('SEED')); if isnan(seed), seed = 1; end
rand('twister', seed); randn('state', seed);

S = load(fullfile(repo,'Local Controller','PRM_V6.mat'), 'G','H','valid_indices','Qi','Qf');
idx = 1:R;
G = S.G(idx); H = S.H(idx); valid_indices = S.valid_indices(idx);
Qi = S.Qi(idx,:); Qf = S.Qf(idx,:);
printf('[demo] roadmaps loaded: %d vehicles, nodes per roadmap: %s\n', R, mat2str(cellfun(@numel,G)'));

% --- rebuild inflated paths (vehicle body as in Precompute_Roadmaps.m) ---
body = [-1.8 -1.8 1.8 1.8; 0.9 -0.9 -0.9 0.9];
nedges = 0; tic;
for i = 1:R
  for k = 1:numel(G{i})
    P = G{i}(k).path; infl = cell(1, numel(P));
    for m = 1:numel(P)
      q = P{m}; n = size(q,2);
      c = cos(q(3,:))'; s = sin(q(3,:))';
      X = q(1,:)' + c*body(1,:) - s*body(2,:);
      Y = q(2,:)' + s*body(1,:) + c*body(2,:);
      ps = polyshape(); ps.PX = X; ps.PY = Y; infl{m} = ps;
      nedges++;
    end
    G{i}(k).inflated_path = infl;
  end
end
printf('[demo] rebuilt %d swept-vehicle polygons in %.1f s\n', nedges, toc);

% --- plan ---
printf('[demo] running %s (seed %d)\n', planner, seed);
t0 = tic;
[Tree, wp] = feval(planner, Qi, Qf, G, H, valid_indices);
tplan = toc(t0);
nsteps = numel(wp{1});
printf('[demo] %s: solution found in %.2f s, tree size %d, %d composite steps\n', planner, tplan, numel(Tree), nsteps);

% goal check
goal_ok = true;
for i = 1:R
  if norm(wp{i}(end).state(1:3) - Qf(i,1:3)) > 1e-3, goal_ok = false; end
end
printf('[demo] all vehicles end at their goal: %d\n', goal_ok);

% --- planner-level check: per composite step, swept polygons of moving
% vehicles / footprints of waiting vehicles must be pairwise disjoint ---
vb = [-1.7 -1.7 1.7 1.7; 0.9 -0.9 -0.9 0.9];
rect = @(q, b) polyshape(q(1) + cos(q(3))*b(1,:) - sin(q(3))*b(2,:), q(2) + sin(q(3))*b(1,:) + cos(q(3))*b(2,:));
step_coll = 0;
for k = 1:nsteps-1
  pol = cell(R,1);
  for v = 1:R
    if isempty(wp{v}(k).ds)
      pol{v} = rect(wp{v}(k).state, vb);
    else
      rp = wp{v}(k).ref_path; c = cos(rp(3,:))'; s = sin(rp(3,:))';
      pol{v} = polyshape(); pol{v}.PX = rp(1,:)' + c*body(1,:) - s*body(2,:); pol{v}.PY = rp(2,:)' + s*body(1,:) + c*body(2,:);
    end
  end
  for i = 1:R-1, for j = i+1:R
    if overlaps(pol{i}, pol{j}), step_coll++; end
  end, end
end
printf('[demo] planner-level check: %d composite steps, swept-volume conflicts: %d\n', nsteps-1, step_coll);

% --- trajectory generation (paper's control stage, Target_Velocities) ---
% sampled every 10 ms; footprint overlaps reported for the nominal 3.4x1.8 m
% body and for a body shrunk by 0.15 m per side (tracking-lag tolerance)
dt = 0.01; v_opt = 5; Xr = cell(R,1); plen = zeros(R,1);
for i = 1:R
  [~, ~, Xr{i}] = Target_Velocities(wp{i}, v_opt, dt);
  plen(i) = sum(cellfun(@(d) sum(d), {wp{i}.ds}));
end
T = min(cellfun(@(x) size(x,2), Xr));
vs = [-1.55 -1.55 1.55 1.55; 0.75 -0.75 -0.75 0.75];
ncoll = 0; ncoll_s = 0; dmin = inf;
for t = 1:T
  for i = 1:R-1
    xi = Xr{i}(2:4,t); if any(isnan(xi)), continue; end
    for j = i+1:R
      xj = Xr{j}(2:4,t); if any(isnan(xj)), continue; end
      dmin = min(dmin, norm(xi(1:2) - xj(1:2)));
      if norm(xi(1:2) - xj(1:2)) < 4.2 && overlaps(rect(xi, vb), rect(xj, vb))
        ncoll++;
        if overlaps(rect(xi, vs), rect(xj, vs)), ncoll_s++; end
      end
    end
  end
end
printf('[demo] trajectories: %d samples (%.2f s at dt=%.2f), path lengths [m]: %s\n', T, T*dt, dt, mat2str(round(plen'*10)/10));
printf('[demo] min centre distance between vehicles: %.2f m; sampled footprint overlaps: %d (nominal body), %d (body shrunk 0.15 m)\n', dmin, ncoll, ncoll_s);
if goal_ok && step_coll == 0
  printf('[demo] RESULT: PASS (%s, %d vehicles, plan %.2f s, %d steps, 0 swept-volume conflicts)\n', planner, R, tplan, nsteps);
else
  printf('[demo] RESULT: FAIL\n'); exit(1);
end
