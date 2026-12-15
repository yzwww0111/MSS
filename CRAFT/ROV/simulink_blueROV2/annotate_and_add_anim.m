function annotate_and_add_anim(modelName, openModel)
% annotate_and_add_anim  Non-destructively annotate all top-level signal lines
% with Chinese meanings AND attach the real-time 3-D Animation_3D_Viewer
% module to your existing (manually edited) SIMblueROV2_System.slx without
% changing your manual block layout or wires!
%
% Usage:
%   annotate_and_add_anim();                    % Applies to SIMblueROV2_System.slx & opens
%   annotate_and_add_anim('SIMblueROV2_System', false);

if nargin < 1 || isempty(modelName)
    modelName = 'SIMblueROV2_System';
end
if nargin < 2
    openModel = true;
end

thisDir = fileparts(mfilename('fullpath'));
addpath(thisDir);
addpath(fullfile(thisDir, 'builders'));

modelFile = fullfile(thisDir, [modelName '.slx']);
if ~exist(modelFile, 'file') && ~bdIsLoaded(modelName)
    error('annotate_and_add_anim:NotFound', 'Model not found: %s', modelFile);
end

init_SIMblueROV2();

if ~bdIsLoaded(modelName)
    load_system(modelFile);
end

% ------------------------------------------------------------------------------
% 1. CHINESE LABELS ON ALL TOP-LEVEL SIGNAL LINES (Preserves ASCII logsout names)
% ------------------------------------------------------------------------------
sigMap = { ...
    'Guidance',       1, 'z_d',       'z_d 期望深度(m)'; ...
    'Guidance',       2, 'zdot_d',    'zdot_d 期望垂速(m/s)'; ...
    'Guidance',       3, 'psi_d',     'psi_d 期望航向(rad)'; ...
    'Guidance',       4, 'r_d',       'r_d 期望艏摇速率(rad/s)'; ...
    'Guidance',       5, 'y_e',       'y_e 横向误差(m)'; ...
    'Controller',     1, 'tau_ctrl',  'tau_ctrl 实际推力(6×1)'; ...
    'Controller',     2, 'tau_cmd',   'tau_cmd 指令推力(6×1)'; ...
    'Controller',     3, 'rpm_cmd',   'rpm_cmd 指令转速(rpm)'; ...
    'Controller',     4, 'rpm',       'rpm 实际转速(rpm)'; ...
    'Environment',    1, 'nu_c',      'nu_c 体海流速度(6×1)'; ...
    'Environment',    2, 'nu_c_dot',  'nu_c_dot 海流加速度(6×1)'; ...
    'Environment',    3, 'tau_wave1', 'tau_wave1 一阶波浪力(6×1)'; ...
    'Environment',    4, 'tau_wave2', 'tau_wave2 二阶漂移力(6×1)'; ...
    'Sum_Tau_Ext',    1, 'tau_ext',   'tau_ext 总合外力(6×1)'; ...
    'BlueROV2_Model', 1, 'nu',        'nu 艇体6维速度'; ...
    'BlueROV2_Model', 2, 'eta',       'eta 地球NED位姿'};

for k = 1:size(sigMap, 1)
    blkPath = [modelName '/' sigMap{k, 1}];
    pIdx    = sigMap{k, 2};
    logName = sigMap{k, 3};
    cnLabel = sigMap{k, 4};

    if getSimulinkBlockHandle(blkPath) == -1
        continue;
    end
    ph = get_param(blkPath, 'PortHandles');
    if numel(ph.Outport) < pIdx
        continue;
    end
    outPort = ph.Outport(pIdx);
    % Keep clean ASCII DataLoggingName for logsout compatibility
    if ~strcmp(sigMap{k,1}, 'Sum_Tau_Ext') && ~strcmp(logName, 'nu_c_dot')
        set_param(outPort, 'DataLogging', 'on', ...
            'DataLoggingNameMode', 'Custom', 'DataLoggingName', logName);
    end
    hLine = get_param(outPort, 'Line');
    if hLine ~= -1
        set_param(hLine, 'Name', cnLabel);
    end
end

% Tag top-level auxiliary blocks in Chinese if present
auxTags = { ...
    'Sum_Tau_Ext', '合外力叠加 (推力+波浪)'; ...
    'Goto_nu',     '速度反馈输出'; ...
    'Goto_eta',    '位姿反馈输出'; ...
    'Goto_nu_c',   '海流速度反馈'; ...
    'Guidance',    '① 制导系统 (深度+航向)'; ...
    'Controller',  '② 控制系统 (控制律+推力分配)'; ...
    'Environment', '③ 海洋环境 (海流+波浪)'; ...
    'BlueROV2_Model', '④ BlueROV2 6自由度本体模型'};
for k = 1:size(auxTags, 1)
    bp = [modelName '/' auxTags{k, 1}];
    if getSimulinkBlockHandle(bp) ~= -1
        slx_tag(bp, auxTags{k, 2});
    end
end

% ------------------------------------------------------------------------------
% 2. ATTACH REAL-TIME 3-D ANIMATION MODULE (Non-destructive via Goto/From taps)
% ------------------------------------------------------------------------------
animPath = [modelName '/Animation_3D_Viewer'];
if getSimulinkBlockHandle(animPath) == -1
    % Add neat Goto taps on Guidance/1 (z_d), Guidance/3 (psi_d), Guidance/5 (y_e)
    addTapGoto(modelName, 'Guidance', 1, 'Goto_zd_anim',   'z_d_anim',   [335 72 405 90]);
    addTapGoto(modelName, 'Guidance', 3, 'Goto_psid_anim', 'psi_d_anim', [335 162 405 180]);
    addTapGoto(modelName, 'Guidance', 5, 'Goto_ye_anim',   'y_e_anim',   [335 280 405 298]);

    % Ensure eta_fb Goto exists (already present in standard top-level)
    if getSimulinkBlockHandle([modelName '/Goto_eta']) == -1
        addTapGoto(modelName, 'BlueROV2_Model', 2, 'Goto_eta', 'eta_fb', [1210 248 1280 272]);
    end

    % Place Animation_3D_Viewer neatly in the lower-right area
    slx_addAnimation3D(modelName, 'Animation_3D_Viewer', [980 430 1190 595]);

    fromSpecs = { ...
        'From_eta_Anim',  'eta_fb',     1, [865 443 935 463]; ...
        'From_zd_Anim',   'z_d_anim',   2, [865 483 935 503]; ...
        'From_psid_Anim', 'psi_d_anim', 3, [865 523 935 543]; ...
        'From_ye_Anim',   'y_e_anim',   4, [865 563 935 583]};
    for i = 1:size(fromSpecs, 1)
        fBlk = [modelName '/' fromSpecs{i, 1}];
        if getSimulinkBlockHandle(fBlk) == -1
            add_block('simulink/Signal Routing/From', fBlk, ...
                'GotoTag', fromSpecs{i, 2}, 'Position', fromSpecs{i, 4}, ...
                'BackgroundColor', 'magenta');
        end
        add_line(modelName, [fromSpecs{i, 1} '/1'], ...
            ['Animation_3D_Viewer/' num2str(fromSpecs{i, 3})], 'autorouting', 'on');
    end
end

% ------------------------------------------------------------------------------
% 3. ADD CHINESE TOP-LEVEL SIGNAL LEGEND ANNOTATION (Idempotent)
% ------------------------------------------------------------------------------
legendHeader = '【顶层信号中文含义总览】';
existingNotes = find_system(modelName, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'annotation');
hasLegend = false;
for k = 1:numel(existingNotes)
    txt = get_param(existingNotes(k), 'Text');
    if contains(txt, legendHeader)
        hasLegend = true;
        break;
    end
end
if ~hasLegend
    legendTxt = sprintf([ ...
        '【顶层信号中文含义总览】\n' ...
        '• 制导输出: z_d 期望深度(m) | zdot_d 期望垂速(m/s) | psi_d 期望航向(rad) | r_d 期望艏摇速率(rad/s) | y_e 横向误差(m)\n' ...
        '• 控制输出: tau_cmd 指令6维力 | tau_ctrl 实际6维推力(N,Nm) | rpm_cmd 指令转速(rpm) | rpm 限幅后实际转速(rpm)\n' ...
        '• 环境输出: nu_c 体海流速度(6×1) | nu_c_dot 海流表观加速度(6×1) | tau_wave1 一阶波浪力 | tau_wave2 二阶平均漂移力\n' ...
        '• 本体状态: tau_ext 总合外力(推力+波浪) | nu 艇体速度 [u,v,w,p,q,r] | eta 地球NED位姿 [N,E,D,φ,θ,ψ]']);
    slx_addAnnotation(modelName, legendTxt, [20 640], 'white');
end

save_system(modelName, modelFile);
fprintf('[annotate_and_add_anim] Updated Chinese signal labels & 3-D Animation on: %s\n', modelFile);
if openModel
    open_system(modelName);
end
end

function addTapGoto(modelName, srcBlk, srcPortIdx, gotoName, tagName, pos)
gPath = [modelName '/' gotoName];
if getSimulinkBlockHandle(gPath) ~= -1
    return;
end
if getSimulinkBlockHandle([modelName '/' srcBlk]) == -1
    return;
end
add_block('simulink/Signal Routing/Goto', gPath, ...
    'GotoTag', tagName, 'Position', pos, 'BackgroundColor', 'magenta');
add_line(modelName, [srcBlk '/' num2str(srcPortIdx)], [gotoName '/1'], 'autorouting', 'on');
end
