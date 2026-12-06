% Minimal Octave replacement for MATLAB's polyshape (MATLAB-only class).
% Replication shim for Fast-dRRT: NOT a general polygon library.
%
% A shape is stored as a union of convex pieces (one per polyshape(x,y)
% call; union() just concatenates pieces). Supported operations are the
% ones the dRRT planners use:
%   polyshape(x,y)   -> one convex piece (vehicle footprint rectangles)
%   union(a,b)       -> piece concatenation
%   overlaps(a,b)    -> true if any piece of a intersects any piece of b
%                       (separating-axis test, exact for convex pieces)
%   intersect(a,b)   -> only emptiness is meaningful: Vertices is empty iff
%                       the two shapes do not overlap
% Pieces are stored as P x K matrices of x / y corner coordinates.
classdef polyshape
  properties
    PX = zeros(0,4);   % P x K x-coordinates of convex pieces
    PY = zeros(0,4);   % P x K y-coordinates
  end
  properties (Dependent)
    Vertices
  end
  methods
    function obj = polyshape(x, y)
      if nargin == 0, return; end
      x = x(:)'; y = y(:)';
      if numel(x) < 4   % pad (repeated vertex = zero-length edge)
        x(end+1:4) = x(end); y(end+1:4) = y(end);
      end
      obj.PX = x; obj.PY = y;
    end
    function v = get.Vertices(obj)
      v = [];
      for p = 1:size(obj.PX,1)
        v = [v; obj.PX(p,:)' obj.PY(p,:)'; NaN NaN];
      end
      if ~isempty(v), v(end,:) = []; end
    end
    function c = union(a, b)
      c = polyshape();
      K = max(size(a.PX,2), size(b.PX,2));
      c.PX = [polyshape.padk(a.PX,K); polyshape.padk(b.PX,K)];
      c.PY = [polyshape.padk(a.PY,K); polyshape.padk(b.PY,K)];
    end
    function c = intersect(a, b)
      if overlaps(a, b), c = a; else, c = polyshape(); end
    end
    function tf = overlaps(a, b)
      tf = false;
      if isempty(a.PX) || isempty(b.PX), return; end
      % global bounding boxes
      if max(a.PX(:)) < min(b.PX(:)) || max(b.PX(:)) < min(a.PX(:)) || ...
         max(a.PY(:)) < min(b.PY(:)) || max(b.PY(:)) < min(a.PY(:))
        return;
      end
      % broad phase: per-piece bounding boxes
      axl = min(a.PX,[],2); axh = max(a.PX,[],2); ayl = min(a.PY,[],2); ayh = max(a.PY,[],2);
      bxl = min(b.PX,[],2); bxh = max(b.PX,[],2); byl = min(b.PY,[],2); byh = max(b.PY,[],2);
      cand = (axl <= bxh') & (bxl' <= axh) & (ayl <= byh') & (byl' <= ayh);
      [ia, ib] = find(cand);
      if isempty(ia), return; end
      AX = a.PX(ia,:); AY = a.PY(ia,:); BX = b.PX(ib,:); BY = b.PY(ib,:);
      sep = false(numel(ia),1);
      for src = 1:2
        if src == 1, EX = AX; EY = AY; else, EX = BX; EY = BY; end
        K = size(EX,2);
        for k = 1:K
          k2 = mod(k, K) + 1;
          nx = -(EY(:,k2) - EY(:,k)); ny = EX(:,k2) - EX(:,k);  % edge normal
          pa = AX .* nx + AY .* ny; pb = BX .* nx + BY .* ny;
          deg = (nx == 0 & ny == 0);
          sep = sep | (~deg & ((max(pa,[],2) < min(pb,[],2)) | (max(pb,[],2) < min(pa,[],2))));
        end
      end
      tf = any(~sep);
    end
  end
  methods (Static)
    function M = padk(M, K)
      if size(M,2) < K
        M = [M repmat(M(:,end), 1, K - size(M,2))];
      end
    end
  end
end
