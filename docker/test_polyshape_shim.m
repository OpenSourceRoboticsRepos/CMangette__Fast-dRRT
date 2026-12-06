% Cross-checks the polyshape shim's overlaps() against a brute-force test
% (vertex containment via inpolygon + pairwise edge-segment intersection)
% on random oriented vehicle rectangles.
addpath(fullfile(getenv('REPO'),'docker','octave_shim'));
rand('twister', 7);
body = [-1.7 -1.7 1.7 1.7; 0.9 -0.9 -0.9 0.9];
N = 3000; mism = 0; npos = 0;
for n = 1:N
  q = [rand(2,2)*8; rand(1,2)*2*pi];
  V = cell(2,1);
  for k = 1:2
    c = cos(q(3,k)); s = sin(q(3,k));
    V{k} = [q(1,k) + c*body(1,:) - s*body(2,:); q(2,k) + s*body(1,:) + c*body(2,:)];
  end
  a = polyshape(V{1}(1,:), V{1}(2,:)); b = polyshape(V{2}(1,:), V{2}(2,:));
  % also exercise union: a2 = a U (far away rectangle)
  a2 = union(a, polyshape(V{1}(1,:)+100, V{1}(2,:)));
  ref = any(inpolygon(V{1}(1,:), V{1}(2,:), V{2}(1,:), V{2}(2,:))) || ...
        any(inpolygon(V{2}(1,:), V{2}(2,:), V{1}(1,:), V{1}(2,:)));
  for e1 = 1:4
    for e2 = 1:4
      p1 = V{1}(:,e1); p2 = V{1}(:,mod(e1,4)+1); p3 = V{2}(:,e2); p4 = V{2}(:,mod(e2,4)+1);
      d = @(a,b,c) (b(1)-a(1))*(c(2)-a(2)) - (b(2)-a(2))*(c(1)-a(1));
      if d(p1,p2,p3)*d(p1,p2,p4) < 0 && d(p3,p4,p1)*d(p3,p4,p2) < 0, ref = true; end
    end
  end
  npos += ref;
  if overlaps(a,b) ~= ref || overlaps(a2,b) ~= ref || isempty(intersect(a,b).Vertices) == ref
    mism++;
  end
end
printf('[shim-test] %d random rectangle pairs (%d overlapping): %d mismatches\n', N, npos, mism);
if mism > 0, exit(1); end
