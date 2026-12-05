% Run the authors' public MATLAB QuEst toolbox (GNU Octave) on the same synthetic
% 5-point problems the C++ harness wrote, and compare with QuEst.cpp.
%   octave-cli --no-gui compare_matlab.m <csv> <toolbox dir>
args = argv();
csvPath = args{1};
tb = args{2};
addpath(fullfile(tb, 'Helpers'));
addpath(fullfile(tb, 'QuEst'));
addpath('/opt/quest/octave_shim');   % +coder/extrinsic.m no-op (MATLAB Coder directive)

fid = fopen(csvPath); hdr = fgetl(fid); fclose(fid);
D = dlmread(csvPath, ',', 1, 0);
sig = D(:,1);
levels = unique(sig)';

printf('[octave] %d problems from %s\n', rows(D), csvPath);
printf('[octave] A = QuEst_5Pt_Ver5_2 (exact paper algorithm, the one ported to QuEst.cpp)\n');
printf('[octave] B = QuEst_Ver1_1 as shipped (QuEst_5Pt_Ver7_8_spd + FindTransDepth_Ver1_0)\n');
printf('[octave] candidate closest to ground truth, errors rho = acos(.)/pi as in the paper\n\n');
printf(' sigma_px | C++ med rhoR  Oct-A med rhoR  Oct-B med rhoR | C++ med rho_t  Oct-A med rho_t  Oct-B med rho_t | med |q_cpp-q_octA| (rho)\n');
printf('----------+---------------------------------------------+------------------------------------------------+----------------------\n');

ok = true;
tA = 0; tB = 0; nT = 0;
for s = levels
  R = D(sig == s, :);
  N = rows(R);
  eRA = zeros(N,1); eTA = eRA; eRB = eRA; eTB = eRA; dq = eRA;
  for k = 1:N
    r = R(k,:);
    m = reshape(r(3:17), 3, 5);
    n = reshape(r(18:32), 3, 5);
    qgt = r(33:36)'; tgt = r(37:39)';
    qcpp = r(42:45)';

    tic; QA = QuEst_5Pt_Ver5_2(m, n); tA = tA + toc;
    eA = QuatError(qgt, QA); [eRA(k), iA] = min(eA);
    TA = FindTransDepth_Ver1_0(m, n, QA(:,iA));
    eTA(k) = TransError(tgt, TA);
    dq(k) = QuatError(qcpp, QA(:,iA));

    tic; sol = QuEst_Ver1_1(m, n); tB = tB + toc;
    eB = QuatError(qgt, sol.Q); [eRB(k), iB] = min(eB);
    eTB(k) = TransError(tgt, sol.T(:,iB));
    nT = nT + 1;
  end
  cppR = R(:,40); cppT = R(:,41);
  printf('%9.2f | %12.3e  %13.3e  %13.3e | %13.3e  %15.3e  %15.3e | %10.3e\n', s, median(cppR), median(eRA), median(eRB), ...
         median(cppT), median(eTA), median(eTB), median(dq));
  if s == 0
    if median(dq) > 1e-6, ok = false; end
  end
  % same algorithm on the same data: medians must agree closely
  if abs(median(eRA) - median(cppR)) > 0.1 * median(cppR) + 1e-8, ok = false; end
end
printf('\n[octave] mean time per call: Ver5_2 %.2f ms, QuEst_Ver1_1 (Ver7_8_spd + translations) %.2f ms (interpreted Octave)\n', ...
       1000*tA/nT, 1000*tB/nT);
if ok
  printf('[octave] C++ and MATLAB (Ver5_2) agree: PASS\n');
else
  printf('[octave] C++ and MATLAB (Ver5_2) disagree: FAIL\n');
end
exit(~ok);
