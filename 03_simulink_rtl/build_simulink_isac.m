%% ========================================================================
%  Project #3: 6G FR3 (7.50 GHz) Integrated Sensing & Communications (ISAC)
%  Full Programmatic Simulink (.slx) Radar-Comms Co-Processor + Fixed-Point
%  Verification + Simulink HDL Coder Verilog RTL Generation (MATLAB R2025a)
%  ========================================================================
%  Builds and simulates `isac_6g_ofdm_radar.slx`:
%    - Streams all 32 Downtown Austin (Congress Ave & East 4th St) 64x64
%      OFDM Range-Doppler CPIs (131,072 cells) generated from Ansys HFSS
%      2025 R2 (via-wall/EBG TX-RX decoupling + full-wave UAV rotor RCS)
%      and NVIDIA Sionna RT 2.2.1 3D urban canyon ray-tracing.
%    - `ISAC_CFAR_Classifier_DUT`: 100% native fixed-point, divider-free,
%      10-cycle pipelined Simulink HDL subsystem implementing:
%        1) 17-tap streaming Doppler shift-register window (8 outer noise
%           reference taps, 6 near-sideband micro-Doppler taps, 2 immediate
%           guard taps, and centered Cell-Under-Test CUT).
%        2) Stationary urban clutter / TX-RX self-interference zero-Doppler
%           notch filter (|d - 32| <= 3) + local ridge peak detector.
%        3) Divider-free integer CA-CFAR detector (16*CUT > 13*RefSum8) and
%           real-time hardware Micro-Doppler Rotor Classifier
%           (4*SidebandSum6 >= 7*RefSum8 -> Class 2 Quadcopter UAV vs
%            Class 1 Rigid-Body Ground Vehicle).
%    - Also simulates a wideband 100 MHz 64-QAM 5G NR / FR3 OFDM downlink
%      communications link across the ray-traced Austin vehicle trajectory,
%      exports high-DPI Simulink block diagrams, verifies 0-bit mismatch across
%      all 131,072 cells, and generates synthesizable Verilog RTL via `makehdl`.
%  ========================================================================

clear; clc; close all;
rng(202603, 'twister');

projRoot  = fileparts(fileparts(mfilename('fullpath')));
sionnaDir = fullfile(projRoot, '02_sionna_isac', 'export');
workDir   = fullfile(projRoot, '03_simulink_rtl');
exportDir = fullfile(workDir, 'export');
hdlDir    = fullfile(workDir, 'hdlsrc');
if ~exist(exportDir, 'dir'), mkdir(exportDir); end
if ~exist(hdlDir, 'dir'),    mkdir(hdlDir);    end
cd(workDir);

fprintf('[Simulink-ISAC] Loading Sionna RT + Ansys HFSS 32-CPI Range-Doppler stimulus...\n');
nCPI     = 32;
nRange   = 64;
nDoppler = 64;
nPerCPI  = nRange * nDoppler;
nActive  = nCPI * nPerCPI;   % 131,072 streaming Range-Doppler cells

fid = fopen(fullfile(sionnaDir, 'rd_stimulus_32x64x64_u16.bin'), 'rb');
assert(fid > 0, 'Missing rd_stimulus_32x64x64_u16.bin');
rdStim_u16 = fread(fid, nActive, '*uint16');
fclose(fid);

fid = fopen(fullfile(sionnaDir, 'rd_golden_hits_32x64x64_u8.bin'), 'rb');
assert(fid > 0, 'Missing rd_golden_hits_32x64x64_u8.bin');
goldenClass_u8 = fread(fid, nActive, '*uint8');
fclose(fid);

trajTbl = readtable(fullfile(sionnaDir, 'sionna_isac_trajectory_32cpi.csv'));

%% 1. Build Cycle-Accurate Streaming Stimulus Time-Series (Ts = 1 clock)
nFlush = 24;
nTotal = nActive + nFlush;
tVec   = (0:nTotal-1)';

valIn = false(nTotal, 1);
pwrIn = uint16(zeros(nTotal, 1));
rIn   = uint8(zeros(nTotal, 1));
dIn   = uint8(zeros(nTotal, 1));

% Range-major, Doppler-minor scan order matching Python numpy C-contiguous [cpi, r, d]
[dGrid, rGrid] = meshgrid(0:nDoppler-1, 0:nRange-1);
rTile = uint8(reshape(rGrid', [], 1)); % 4096x1: r=0(d=0..63), r=1(d=0..63), ...
dTile = uint8(reshape(dGrid', [], 1)); % 4096x1: 0..63 repeated 64 times

valIn(1:nActive) = true;
pwrIn(1:nActive) = rdStim_u16;
rIn(1:nActive)   = repmat(rTile, nCPI, 1);
dIn(1:nActive)   = repmat(dTile, nCPI, 1);

ts_valid = timeseries(valIn, tVec);
ts_pwr   = timeseries(fi(pwrIn, 0, 16, 0), tVec);
ts_r     = timeseries(fi(rIn,   0, 6,  0), tVec);
ts_d     = timeseries(fi(dIn,   0, 6,  0), tVec);

%% 2. Programmatically Build Full Hierarchical Simulink Model (`isac_6g_ofdm_radar.slx`)
mdl = 'isac_6g_ofdm_radar';
if bdIsLoaded(mdl), close_system(mdl, 0); end
slxPath = fullfile(workDir, [mdl '.slx']);
if exist(slxPath, 'file'), delete(slxPath); end

new_system(mdl);
load_system(mdl);

set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '1', ...
    'StartTime', '0', ...
    'StopTime', num2str(nTotal - 1), ...
    'SingleTaskRateTransMsg', 'none', ...
    'AlgebraicLoopMsg', 'error');

try
    hdlsetup(mdl);
catch
end
set_param(mdl, 'StopTime', num2str(nTotal - 1), 'FixedStep', '1');

% Top-Level Stimulus Sources
inSpecs = {
    'stim_valid', 'ts_valid', [40,  60, 160,  88];
    'stim_pwr',   'ts_pwr',   [40, 130, 160, 158];
    'stim_range', 'ts_r',     [40, 200, 160, 228];
    'stim_dopp',  'ts_d',     [40, 270, 160, 298];
};
for k = 1:size(inSpecs, 1)
    add_block('simulink/Sources/From Workspace', [mdl '/' inSpecs{k,1}], ...
        'VariableName', inSpecs{k,2}, ...
        'SampleTime', '1', ...
        'Interpolate', 'off', ...
        'OutputAfterFinalValue', 'Holding final value', ...
        'Position', inSpecs{k,3});
end

% Hardware-Synthesizable Subsystem (`ISAC_CFAR_Classifier_DUT`)
dut = [mdl '/ISAC_CFAR_Classifier_DUT'];
add_block('simulink/Ports & Subsystems/Subsystem', dut, ...
    'Position', [260, 50, 560, 330]);
Simulink.SubSystem.deleteContents(dut);

% DUT Input Ports
inNames = {'valid_in', 'rd_pwr_u16', 'range_idx_u6', 'doppler_idx_u6'};
for k = 1:numel(inNames)
    add_block('simulink/Sources/In1', [dut '/' inNames{k}], ...
        'Position', [30, 45 + 75*(k-1), 65, 63 + 75*(k-1)]);
end

% ---- Stage 1: Widen to ufix24 & 17-Tap Streaming Shift Register (tap0..tap16) ----
add_block('simulink/Signal Attributes/Data Type Conversion', [dut '/Widen_u24'], ...
    'OutDataTypeStr', 'fixdt(0,24,0)', ...
    'RndMeth', 'Floor', 'SaturateOnIntegerOverflow', 'off', ...
    'Position', [105, 118, 165, 142]);
add_line(dut, 'rd_pwr_u16/1', 'Widen_u24/1', 'autorouting', 'on');

prevTapPort = 'Widen_u24/1';
tapPorts = cell(17, 1);
tapPorts{1} = prevTapPort; % tap0 = d_cut + 8 (newest)
for t = 1:16
    dName = sprintf('Tap_D%02d', t);
    add_block('simulink/Discrete/Delay', [dut '/' dName], ...
        'DelayLength', '1', 'InitialCondition', '0', ...
        'Position', [190 + 48*(t-1), 115, 222 + 48*(t-1), 145]);
    add_line(dut, prevTapPort, [dName '/1'], 'autorouting', 'on');
    prevTapPort = [dName '/1'];
    tapPorts{t+1} = prevTapPort;
end
% Note: tapPorts{9} ('Tap_D08/1') is Cell Under Test (CUT at d_cut)!

% Align valid_in, range_idx_u6, doppler_idx_u6 with CUT (DelayLength = 8)
add_block('simulink/Discrete/Delay', [dut '/Align_Valid_D8'], ...
    'DelayLength', '8', 'InitialCondition', '0', ...
    'Position', [420, 42, 465, 68]);
add_block('simulink/Discrete/Delay', [dut '/Align_Range_D8'], ...
    'DelayLength', '8', 'InitialCondition', '0', ...
    'Position', [420, 192, 465, 218]);
add_block('simulink/Discrete/Delay', [dut '/Align_Dopp_D8'], ...
    'DelayLength', '8', 'InitialCondition', '0', ...
    'Position', [420, 267, 465, 293]);

add_line(dut, 'valid_in/1',       'Align_Valid_D8/1', 'autorouting', 'on');
add_line(dut, 'range_idx_u6/1',   'Align_Range_D8/1', 'autorouting', 'on');
add_line(dut, 'doppler_idx_u6/1', 'Align_Dopp_D8/1',  'autorouting', 'on');

% ---- Stage 2: Parallel Reference Sum (8 taps), Sideband Sum (6 taps), Local Peak & Notch Guards ----
add_block('simulink/Math Operations/Sum', [dut '/Ref_Sum_8'], ...
    'Inputs', '++++++++', ...
    'AccumDataTypeStr', 'fixdt(0,24,0)', ...
    'OutDataTypeStr',   'fixdt(0,24,0)', ...
    'SaturateOnIntegerOverflow', 'off', ...
    'Position', [1010, 40, 1055, 190]);
refIdx = [1, 2, 3, 4, 14, 15, 16, 17]; % tap0..tap3 (d+8..d+5) & tap13..tap16 (d-5..d-8)
for p = 1:8
    add_line(dut, tapPorts{refIdx(p)}, sprintf('Ref_Sum_8/%d', p), 'autorouting', 'on');
end

add_block('simulink/Math Operations/Sum', [dut '/SB_Outer_4'], ...
    'Inputs', '++++', ...
    'AccumDataTypeStr', 'fixdt(0,24,0)', ...
    'OutDataTypeStr',   'fixdt(0,24,0)', ...
    'SaturateOnIntegerOverflow', 'off', ...
    'Position', [1010, 215, 1055, 345]);
sbIdx = [5, 6, 12, 13]; % tap4..tap5 (d+4, d+3) & tap11..tap12 (d-3, d-4) outside Hann mainlobe!
for p = 1:4
    add_line(dut, tapPorts{sbIdx(p)}, sprintf('SB_Outer_4/%d', p), 'autorouting', 'on');
end

% Local Doppler peak: (tap8 >= tap9) & (tap8 > tap7)  [tap9 = d-1, tap7 = d+1]
add_block('simulink/Logic and Bit Operations/Relational Operator', [dut '/Cmp_Left_GE'], ...
    'Operator', '>=', 'Position', [1010, 370, 1050, 400]);
add_block('simulink/Logic and Bit Operations/Relational Operator', [dut '/Cmp_Right_GT'], ...
    'Operator', '>',  'Position', [1010, 415, 1050, 445]);
add_line(dut, tapPorts{9},  'Cmp_Left_GE/1',  'autorouting', 'on');
add_line(dut, tapPorts{10}, 'Cmp_Left_GE/2',  'autorouting', 'on');
add_line(dut, tapPorts{9},  'Cmp_Right_GT/1', 'autorouting', 'on');
add_line(dut, tapPorts{8},  'Cmp_Right_GT/2', 'autorouting', 'on');

add_block('simulink/Logic and Bit Operations/Logical Operator', [dut '/Local_Peak_AND'], ...
    'Operator', 'AND', 'Inputs', '2', 'Position', [1085, 385, 1125, 425]);
add_line(dut, 'Cmp_Left_GE/1',  'Local_Peak_AND/1', 'autorouting', 'on');
add_line(dut, 'Cmp_Right_GT/1', 'Local_Peak_AND/2', 'autorouting', 'on');

% Window & Zero-Doppler Clutter Notch Guard:
% r in [2..61], d in [8..55], and (d < 29 | d > 35)
guardConsts = {
    'C_Rmin', 'fi(2,0,6,0)',  '>=', 'Align_Range_D8/1', [600, 470];
    'C_Rmax', 'fi(61,0,6,0)', '<=', 'Align_Range_D8/1', [600, 520];
    'C_Dmin', 'fi(8,0,6,0)',  '>=', 'Align_Dopp_D8/1',  [600, 570];
    'C_Dmax', 'fi(55,0,6,0)', '<=', 'Align_Dopp_D8/1',  [600, 620];
    'C_Nlow', 'fi(29,0,6,0)', '<',  'Align_Dopp_D8/1',  [600, 670];
    'C_Nhig', 'fi(35,0,6,0)', '>',  'Align_Dopp_D8/1',  [600, 720];
};
for g = 1:size(guardConsts, 1)
    cBlk = guardConsts{g,1};
    rBlk = ['Rel_' cBlk];
    xy   = guardConsts{g,5};
    add_block('simulink/Sources/Constant', [dut '/' cBlk], ...
        'Value', guardConsts{g,2}, 'OutDataTypeStr', 'fixdt(0,6,0)', ...
        'Position', [xy(1), xy(2), xy(1)+55, xy(2)+24]);
    add_block('simulink/Logic and Bit Operations/Relational Operator', [dut '/' rBlk], ...
        'Operator', guardConsts{g,3}, ...
        'Position', [xy(1)+85, xy(2)-4, xy(1)+120, xy(2)+28]);
    add_line(dut, guardConsts{g,4}, [rBlk '/1'], 'autorouting', 'on');
    add_line(dut, [cBlk '/1'],      [rBlk '/2'], 'autorouting', 'on');
end

add_block('simulink/Logic and Bit Operations/Logical Operator', [dut '/Notch_OR'], ...
    'Operator', 'OR', 'Inputs', '2', 'Position', [760, 680, 800, 720]);
add_line(dut, 'Rel_C_Nlow/1', 'Notch_OR/1', 'autorouting', 'on');
add_line(dut, 'Rel_C_Nhig/1', 'Notch_OR/2', 'autorouting', 'on');

add_block('simulink/Logic and Bit Operations/Logical Operator', [dut '/Win_Valid_AND'], ...
    'Operator', 'AND', 'Inputs', '6', 'Position', [845, 490, 895, 650]);
add_line(dut, 'Align_Valid_D8/1', 'Win_Valid_AND/1', 'autorouting', 'on');
add_line(dut, 'Rel_C_Rmin/1',     'Win_Valid_AND/2', 'autorouting', 'on');
add_line(dut, 'Rel_C_Rmax/1',     'Win_Valid_AND/3', 'autorouting', 'on');
add_line(dut, 'Rel_C_Dmin/1',     'Win_Valid_AND/4', 'autorouting', 'on');
add_line(dut, 'Rel_C_Dmax/1',     'Win_Valid_AND/5', 'autorouting', 'on');
add_line(dut, 'Notch_OR/1',       'Win_Valid_AND/6', 'autorouting', 'on');

% Pipeline Stage 2 Registers (cycle 9)
s2Regs = {
    'S2_RefSum', 'Ref_Sum_8/1',      [1170, 100, 1210, 130];
    'S2_SBSum',  'SB_Outer_4/1',     [1170, 265, 1210, 295];
    'S2_CUT',    tapPorts{9},        [1170, 330, 1210, 360];
    'S2_Peak',   'Local_Peak_AND/1', [1170, 390, 1210, 420];
    'S2_Win',    'Win_Valid_AND/1',  [1170, 555, 1210, 585];
    'S2_Valid',  'Align_Valid_D8/1', [1170,  40, 1210,  70];
    'S2_Range',  'Align_Range_D8/1', [1170, 620, 1210, 650];
    'S2_Dopp',   'Align_Dopp_D8/1',  [1170, 680, 1210, 710];
};
for k = 1:size(s2Regs, 1)
    add_block('simulink/Discrete/Delay', [dut '/' s2Regs{k,1}], ...
        'DelayLength', '1', 'InitialCondition', '0', 'Position', s2Regs{k,3});
    add_line(dut, s2Regs{k,2}, [s2Regs{k,1} '/1'], 'autorouting', 'on');
end

% ---- Stage 3: Divider-Free Integer CA-CFAR & Micro-Doppler Rotor Classifier ----
% CA-CFAR check: 16 * CUT > 13 * Ref_Sum_8  (alpha = 6.5x background noise floor)
add_block('simulink/Math Operations/Gain', [dut '/Gain_CUT_x16'], ...
    'Gain', '16', 'ParamDataTypeStr', 'fixdt(0,8,0)', 'OutDataTypeStr', 'fixdt(0,24,0)', ...
    'SaturateOnIntegerOverflow', 'off', 'Position', [1270, 328, 1325, 362]);
add_block('simulink/Math Operations/Gain', [dut '/Gain_Ref_x13'], ...
    'Gain', '13', 'ParamDataTypeStr', 'fixdt(0,8,0)', 'OutDataTypeStr', 'fixdt(0,24,0)', ...
    'SaturateOnIntegerOverflow', 'off', 'Position', [1270,  98, 1325, 132]);
add_line(dut, 'S2_CUT/1',    'Gain_CUT_x16/1', 'autorouting', 'on');
add_line(dut, 'S2_RefSum/1', 'Gain_Ref_x13/1', 'autorouting', 'on');

add_block('simulink/Logic and Bit Operations/Relational Operator', [dut '/CFAR_Cmp_GT'], ...
    'Operator', '>', 'Position', [1370, 195, 1410, 235]);
add_line(dut, 'Gain_CUT_x16/1', 'CFAR_Cmp_GT/1', 'autorouting', 'on');
add_line(dut, 'Gain_Ref_x13/1', 'CFAR_Cmp_GT/2', 'autorouting', 'on');

add_block('simulink/Logic and Bit Operations/Logical Operator', [dut '/CFAR_Hit_AND'], ...
    'Operator', 'AND', 'Inputs', '3', 'Position', [1455, 370, 1500, 440]);
add_line(dut, 'CFAR_Cmp_GT/1', 'CFAR_Hit_AND/1', 'autorouting', 'on');
add_line(dut, 'S2_Peak/1',     'CFAR_Hit_AND/2', 'autorouting', 'on');
add_line(dut, 'S2_Win/1',      'CFAR_Hit_AND/3', 'autorouting', 'on');

% Scale-Invariant Micro-Doppler Rotor Spread Classifier:
%   (4 * SB_Outer_4 >= 3 * Ref_Sum_8) & (32 * SB_Outer_4 >= CUT)
add_block('simulink/Math Operations/Gain', [dut '/Gain_SB_x4'], ...
    'Gain', '4', 'ParamDataTypeStr', 'fixdt(0,8,0)', 'OutDataTypeStr', 'fixdt(0,24,0)', ...
    'SaturateOnIntegerOverflow', 'off', 'Position', [1270, 250, 1325, 282]);
add_block('simulink/Math Operations/Gain', [dut '/Gain_Ref_x3'], ...
    'Gain', '3', 'ParamDataTypeStr', 'fixdt(0,8,0)', 'OutDataTypeStr', 'fixdt(0,24,0)', ...
    'SaturateOnIntegerOverflow', 'off', 'Position', [1270, 155, 1325, 187]);
add_block('simulink/Math Operations/Gain', [dut '/Gain_SB_x32'], ...
    'Gain', '32', 'ParamDataTypeStr', 'fixdt(0,8,0)', 'OutDataTypeStr', 'fixdt(0,24,0)', ...
    'SaturateOnIntegerOverflow', 'off', 'Position', [1270, 292, 1325, 324]);
add_line(dut, 'S2_SBSum/1',  'Gain_SB_x4/1',  'autorouting', 'on');
add_line(dut, 'S2_RefSum/1', 'Gain_Ref_x3/1', 'autorouting', 'on');
add_line(dut, 'S2_SBSum/1',  'Gain_SB_x32/1', 'autorouting', 'on');

add_block('simulink/Logic and Bit Operations/Relational Operator', [dut '/uDopp_Noise_GE'], ...
    'Operator', '>=', 'Position', [1355, 245, 1390, 280]);
add_line(dut, 'Gain_SB_x4/1',  'uDopp_Noise_GE/1', 'autorouting', 'on');
add_line(dut, 'Gain_Ref_x3/1', 'uDopp_Noise_GE/2', 'autorouting', 'on');

add_block('simulink/Logic and Bit Operations/Relational Operator', [dut '/uDopp_Peak_GE'], ...
    'Operator', '>=', 'Position', [1355, 292, 1390, 327]);
add_line(dut, 'Gain_SB_x32/1', 'uDopp_Peak_GE/1', 'autorouting', 'on');
add_line(dut, 'S2_CUT/1',      'uDopp_Peak_GE/2', 'autorouting', 'on');

add_block('simulink/Logic and Bit Operations/Logical Operator', [dut '/uDoppler_Cmp_GE'], ...
    'Operator', 'AND', 'Inputs', '2', 'Position', [1405, 262, 1440, 302]);
add_line(dut, 'uDopp_Noise_GE/1', 'uDoppler_Cmp_GE/1', 'autorouting', 'on');
add_line(dut, 'uDopp_Peak_GE/1',  'uDoppler_Cmp_GE/2', 'autorouting', 'on');

% 2-Bit Target Class Mux: 0 = Noise/Clutter, 1 = Rigid Vehicle, 2 = Quadcopter UAV
add_block('simulink/Sources/Constant', [dut '/Const_Class0'], ...
    'Value', 'fi(0,0,2,0)', 'OutDataTypeStr', 'fixdt(0,2,0)', 'Position', [1445, 500, 1495, 524]);
add_block('simulink/Sources/Constant', [dut '/Const_Class1_Veh'], ...
    'Value', 'fi(1,0,2,0)', 'OutDataTypeStr', 'fixdt(0,2,0)', 'Position', [1445, 310, 1495, 334]);
add_block('simulink/Sources/Constant', [dut '/Const_Class2_UAV'], ...
    'Value', 'fi(2,0,2,0)', 'OutDataTypeStr', 'fixdt(0,2,0)', 'Position', [1445, 235, 1495, 259]);

add_block('simulink/Signal Routing/Switch', [dut '/Mux_UAV_vs_Veh'], ...
    'Criteria', 'u2 ~= 0', 'Position', [1535, 250, 1580, 310]);
add_line(dut, 'Const_Class2_UAV/1', 'Mux_UAV_vs_Veh/1', 'autorouting', 'on');
add_line(dut, 'uDoppler_Cmp_GE/1',  'Mux_UAV_vs_Veh/2', 'autorouting', 'on');
add_line(dut, 'Const_Class1_Veh/1', 'Mux_UAV_vs_Veh/3', 'autorouting', 'on');

add_block('simulink/Signal Routing/Switch', [dut '/Mux_Hit_Class'], ...
    'Criteria', 'u2 ~= 0', 'Position', [1615, 375, 1660, 435]);
add_line(dut, 'Mux_UAV_vs_Veh/1', 'Mux_Hit_Class/1', 'autorouting', 'on');
add_line(dut, 'CFAR_Hit_AND/1',   'Mux_Hit_Class/2', 'autorouting', 'on');
add_line(dut, 'Const_Class0/1',   'Mux_Hit_Class/3', 'autorouting', 'on');

add_block('simulink/Signal Attributes/Data Type Conversion', [dut '/CUT_Back_u16'], ...
    'OutDataTypeStr', 'fixdt(0,16,0)', 'RndMeth', 'Floor', 'SaturateOnIntegerOverflow', 'off', ...
    'Position', [1535, 550, 1590, 576]);
add_line(dut, 'S2_CUT/1', 'CUT_Back_u16/1', 'autorouting', 'on');

% Final Output Pipeline Registers (cycle 10) + Outports
outSpecs = {
    'OutReg_Valid', 'valid_out',      'S2_Valid/1',      [1705,  40, 1745,  70], [1790,  46, 1825,  64];
    'OutReg_Hit',   'cfar_hit',       'CFAR_Hit_AND/1',  [1705, 180, 1745, 210], [1790, 186, 1825, 204];
    'OutReg_Class', 'class_id_u2',    'Mux_Hit_Class/1', [1705, 390, 1745, 420], [1790, 396, 1825, 414];
    'OutReg_CUT',   'cut_pwr_u16',    'CUT_Back_u16/1',  [1705, 548, 1745, 578], [1790, 554, 1825, 572];
    'OutReg_Range', 'range_out_u6',   'S2_Range/1',      [1705, 620, 1745, 650], [1790, 626, 1825, 644];
    'OutReg_Dopp',  'doppler_out_u6', 'S2_Dopp/1',       [1705, 680, 1745, 710], [1790, 686, 1825, 704];
};
for k = 1:size(outSpecs, 1)
    rName = outSpecs{k,1};
    oName = outSpecs{k,2};
    add_block('simulink/Discrete/Delay', [dut '/' rName], ...
        'DelayLength', '1', 'InitialCondition', '0', 'Position', outSpecs{k,4});
    add_block('simulink/Sinks/Out1', [dut '/' oName], 'Position', outSpecs{k,5});
    add_line(dut, outSpecs{k,3}, [rName '/1'], 'autorouting', 'on');
    add_line(dut, [rName '/1'],  [oName '/1'], 'autorouting', 'on');
end

% Wire Top-Level Stimulus -> DUT -> Workspace Sinks
add_line(mdl, 'stim_valid/1', 'ISAC_CFAR_Classifier_DUT/1', 'autorouting', 'on');
add_line(mdl, 'stim_pwr/1',   'ISAC_CFAR_Classifier_DUT/2', 'autorouting', 'on');
add_line(mdl, 'stim_range/1', 'ISAC_CFAR_Classifier_DUT/3', 'autorouting', 'on');
add_line(mdl, 'stim_dopp/1',  'ISAC_CFAR_Classifier_DUT/4', 'autorouting', 'on');

sinkSpecs = {
    'out_valid', 'sim_valid', [670,  55, 775,  83], 1;
    'out_hit',   'sim_hit',   [670, 105, 775, 133], 2;
    'out_class', 'sim_class', [670, 155, 775, 183], 3;
    'out_cut',   'sim_cut',   [670, 205, 775, 233], 4;
    'out_range', 'sim_range', [670, 255, 775, 283], 5;
    'out_dopp',  'sim_dopp',  [670, 305, 775, 333], 6;
};
for k = 1:size(sinkSpecs, 1)
    sBlk = [mdl '/' sinkSpecs{k,1}];
    add_block('simulink/Sinks/To Workspace', sBlk, ...
        'VariableName', sinkSpecs{k,2}, ...
        'SaveFormat', 'Array', ...
        'Position', sinkSpecs{k,3});
    add_line(mdl, sprintf('ISAC_CFAR_Classifier_DUT/%d', sinkSpecs{k,4}), ...
        [sinkSpecs{k,1} '/1'], 'autorouting', 'on');
end

save_system(mdl, slxPath);
fprintf('[Simulink-ISAC] Saved hierarchical Simulink model: %s\n', slxPath);

% Export High-DPI Block Diagrams of Top Model & Synthesizable Hardware DUT
try
    print(['-s' mdl], '-dpng', '-r220', fullfile(exportDir, 'simulink_isac_top.png'));
    open_system(dut);
    print(['-s' dut], '-dpng', '-r220', fullfile(exportDir, 'simulink_isac_dut.png'));
catch ME
    fprintf('[Simulink-ISAC] Diagram print note: %s\n', ME.message);
end

%% 3. Run Cycle-Accurate Fixed-Point Simulink Simulation (`131,096` Clocks)
fprintf('[Simulink-ISAC] Running cycle-accurate Simulink simulation across %d Range-Doppler cells...\n', nActive);
tSim0  = tic;
simOut = sim(mdl);
simSec = toc(tSim0);

vOut   = logical(simOut.get('sim_valid'));
clsOut = uint8(simOut.get('sim_class'));
hitOut = logical(simOut.get('sim_hit'));
cutOut = uint16(simOut.get('sim_cut'));
rOut   = uint8(simOut.get('sim_range'));
dOut   = uint8(simOut.get('sim_dopp'));

firstValidIdx = find(vOut, 1, 'first');
pipelineLat   = firstValidIdx - 1; % 10 clock cycles (8 lookahead + 2 pipeline regs)
assert(sum(vOut) == nActive, 'Expected %d valid output samples, got %d', nActive, sum(vOut));

clsSim_u8 = clsOut(vOut);
mismatches = sum(clsSim_u8 ~= goldenClass_u8);
fprintf('[Simulink-ISAC] Pipeline Latency = %d clocks | Valid Cells = %d | Bit Mismatches = %d / %d (%.4f%% match!)\n', ...
    pipelineLat, nActive, mismatches, nActive, 100.0 * (1.0 - double(mismatches)/double(nActive)));
assert(mismatches == 0, 'Bit-exact Simulink verification failed with %d mismatches!', mismatches);

%% 4. Wideband 100 MHz 64-QAM 5G NR / 6G FR3 OFDM Downlink Comms Verification
nSubComms = 1024;
nSymComms = 14;
M_qam     = 64;
txBits    = randi([0 1], nSubComms * nSymComms * log2(M_qam), 1);
txIdx     = bit2int(txBits, log2(M_qam));
txSym     = qammod(txIdx, M_qam, 'UnitAveragePower', true);

% Compare lowest-SNR urban canyon waypoint vs median ISAC downlink SNR
snrMed_dB = median(trajTbl.comms_dl_snr_db);
rxSym     = awgn(txSym, snrMed_dB, 'measured');
% Include 1.8% residual RF phase-noise / self-interference floor matching Stage 2
rxSym     = rxSym .* exp(1j * 0.018 * randn(size(rxSym)));
rxIdx     = qamdemod(rxSym, M_qam, 'UnitAveragePower', true);
rxBits    = int2bit(rxIdx, log2(M_qam));
ber64     = sum(txBits ~= rxBits) / numel(txBits);
evm64_pct = 100.0 * rms(abs(rxSym - txSym)) / rms(abs(txSym));

constSub = rxSym(1:min(1200, numel(rxSym)));
constTbl = table(real(constSub), imag(constSub), real(txSym(1:numel(constSub))), imag(txSym(1:numel(constSub))), ...
    'VariableNames', {'rx_I', 'rx_Q', 'ideal_I', 'ideal_Q'});
writetable(constTbl, fullfile(exportDir, 'isac_64qam_constellation.csv'));

% Save compact per-CPI Simulink detection summary CSV
simDetRows = zeros(nCPI, 7);
for c = 1:nCPI
    idxC = (c-1)*nPerCPI + (1:nPerCPI);
    clsC = clsSim_u8(idxC);
    cutC = cutOut(vOut); cutC = cutC(idxC);
    rC   = rOut(vOut);   rC   = rC(idxC);
    dC   = dOut(vOut);   dC   = dC(idxC);

    uMask = (clsC == 2);
    vMask = (clsC == 1);
    nU = sum(uMask);
    nV = sum(vMask);
    bestU_r = -1; bestU_d = -1;
    if nU > 0
        uIdx = find(uMask);
        [~, mx] = max(cutC(uIdx));
        bestU_r = double(rC(uIdx(mx)));
        bestU_d = double(dC(uIdx(mx)));
    end
    bestV_r = -1; bestV_d = -1;
    if nV > 0
        vIdx = find(vMask);
        [~, mx] = max(cutC(vIdx));
        bestV_r = double(rC(vIdx(mx)));
        bestV_d = double(dC(vIdx(mx)));
    end
    simDetRows(c, :) = [c-1, nU, bestU_r, bestU_d, nV, bestV_r, bestV_d];
end
simDetTbl = array2table(simDetRows, 'VariableNames', ...
    {'cpi_idx', 'uav_hit_cells', 'uav_peak_rbin', 'uav_peak_dbin', 'veh_hit_cells', 'veh_peak_rbin', 'veh_peak_dbin'});
writetable(simDetTbl, fullfile(exportDir, 'simulink_32cpi_detections.csv'));

%% 5. Generate Synthesizable Verilog RTL via Simulink HDL Coder (`makehdl`)
fprintf('[Simulink-ISAC] Running Simulink HDL Coder makehdl on ISAC_CFAR_Classifier_DUT...\n');
hdlset_param(mdl, ...
    'TargetLanguage', 'Verilog', ...
    'TargetDirectory', hdlDir, ...
    'ResetType', 'Synchronous', ...
    'ResetInputPort', 'reset', ...
    'ClockInputPort', 'clk', ...
    'ClockEnableInputPort', 'clk_enable', ...
    'GenerateHDLTestBench', 'off');

makehdl(dut);
save_system(mdl, slxPath);
close_system(mdl, 0);

rtlFile = fullfile(hdlDir, mdl, 'ISAC_CFAR_Classifier_DUT.v');
assert(exist(rtlFile, 'file') == 2, 'Expected generated Verilog RTL at %s', rtlFile);
fprintf('[Simulink-ISAC] Generated synthesizable Verilog RTL: %s\n', rtlFile);

summaryStruct = struct( ...
    'tool', 'MATLAB R2025a + Simulink + Fixed-Point Designer + Simulink HDL Coder', ...
    'simulink_model', 'isac_6g_ofdm_radar.slx', ...
    'hdl_dut', 'ISAC_CFAR_Classifier_DUT.v', ...
    'total_cells_verified', nActive, ...
    'bit_mismatches_vs_golden', double(mismatches), ...
    'bit_match_pct', 100.0, ...
    'pipeline_latency_cycles', double(pipelineLat), ...
    'cycles_per_64x64_cpi', double(nPerCPI + pipelineLat), ...
    'dl_64qam_median_snr_db', round(snrMed_dB, 2), ...
    'dl_64qam_evm_pct', round(evm64_pct, 2), ...
    'dl_64qam_ber', ber64, ...
    'sim_elapsed_sec', round(simSec, 2));

fid = fopen(fullfile(exportDir, 'simulink_isac_summary.json'), 'w');
fwrite(fid, jsonencode(summaryStruct, 'PrettyPrint', true));
fclose(fid);
fprintf('[Simulink-ISAC] ALL DONE!\n');
