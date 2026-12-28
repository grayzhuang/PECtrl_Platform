function libraryFile = BuildPeLibrary()
%BUILDPELIBRARY 从平台 PI 源码生成 Simulink C Caller 库，并检查端口。
% 每次在 Build/Simulink 下建独立目录，不覆盖已生成或已打开的模型。
%   libraryFile = BuildPeLibrary();
%   open_system(libraryFile);
% SPDX-License-Identifier: Apache-2.0

    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    source = fullfile(root, 'A03_ControlLib', 'Common', 'Regulator');
    libraryName = 'PeControlLib';
    if bdIsLoaded(libraryName)
        error('PE:InUse', '请先保存并关闭当前 PeControlLib 库。');
    end

    buildRoot = fullfile(root, 'Build', 'Simulink');
    if ~isfolder(buildRoot)
        mkdir(buildRoot);
    end
    outputFolder = tempname(buildRoot);
    mkdir(outputFolder);
    libraryFile = fullfile(outputFolder, [libraryName '.slx']);
    initialFolder = pwd;
    restoreFolder = onCleanup(@() cd(initialFolder));
    cd(outputFolder);

    importer = Simulink.CodeImporter;
    importer.LibraryFileName = libraryName;
    importer.OutputFolder = outputFolder;
    importer.CustomCode.InterfaceHeaders = 'PI_Reg.h';
    importer.CustomCode.IncludePaths = source;
    importer.CustomCode.SourceFiles = fullfile(source, 'PI_Reg.c');
    importer.Options.CreateTestHarness = false;
    parse(importer);
    if ~importer.ParseInfo.Success
        disp(importer.ParseInfo.Errors);
        error('PE:Parse', '无法解析 PI 接口。');
    end

    func = getFunctions(importer.ParseInfo, 'PI_Reg_Step');
    args = func.PortSpecification.InputArguments;
    expected = {'Err', 'Kp', 'Ki_Ts', 'Lower', 'Upper', 'Integral', ...
                'Cmd', 'Next_Integral'};
    if ~isequal({args.Name}, expected)
        error('PE:Signature', 'PI 头文件发生变化，请先核对 C Caller 映射。');
    end
    % C 指针默认推断为双向端口。两个指针都只写入一个单精度输出。
    for index = 7:8
        args(index).Scope = 'Output';
        args(index).Size = '1';
    end
    func.PortSpecification.ReturnArgument.Label = 'is_Valid';
    importer.import('Functions', {'PI_Reg_Step'});

    load_system(libraryFile);
    cleanupLibrary = onCleanup(@() close_system(libraryName, 0));
    block = find_system(libraryName, 'LookUnderMasks', 'all', 'BlockType', 'CCaller');
    assert(isscalar(block) && strcmp(get_param(block{1}, 'FunctionName'), ...
        'PI_Reg_Step'), 'PE:Function', '未找到预期的 C Caller。');
    ports = get_param(block{1}, 'Ports');
    assert(isequal(ports(1:2), [6 3]), 'PE:Ports', 'PI 端口数量不符合接口定义。');
    fprintf('C Caller: PI_Reg_Step (6 inputs, 3 outputs)\n%s\n', libraryFile);
end
