function playback = ballbotVibrationPlaybackData(source)
%BALLBOTVIBRATIONPLAYBACKDATA Normalize measured vibration playback data.
%   playback = BALLBOTVIBRATIONPLAYBACKDATA(source) accepts either a
%   struct or a capture file and returns the layout consumed by
%   ballbotVibrationPlaybackSample:
%     time       Nx1 [s]
%     accelBody  Nx3 additive IMU-frame specific force [m/s^2]
%     gyroBody   Nx3 additive IMU-frame angular rate [rad/s]
%     accelWorld Nx3 world-frame floor acceleration [m/s^2]
%
%   Struct field aliases are time/t, accelBody/accelerationBody/accel,
%   gyroBody/gyro, and accelWorld/floorAccelWorld.  A CSV file uses the
%   column order [t ax ay az gx gy gz awx awy awz]; absent channel groups
%   may be omitted.  A MAT file may contain a playback struct or the
%   aliased variables directly.

playback = struct( ...
    'enabled', false, ...
    'file', '', ...
    'time', zeros(0, 1), ...
    'accelBody', zeros(0, 3), ...
    'gyroBody', zeros(0, 3), ...
    'accelWorld', zeros(0, 3), ...
    'loop', false, ...
    'meanRemoval', false, ...
    'scale', 1.0, ...
    'plantCouplingEnabled', true);

if nargin < 1 || isempty(source)
    return
end

if ischar(source) || isstring(source)
    file = char(source);
    if ~isfile(file)
        error('ballbotVibrationPlaybackData:missingFile', ...
            'playback file not found: %s', file);
    end
    playback.file = file;
    [~, ~, extension] = fileparts(file);
    switch lower(extension)
        case '.mat'
            loaded = load(file);
            if isfield(loaded, 'playback')
                source = loaded.playback;
            else
                source = loaded;
            end
        case '.csv'
            raw = readmatrix(file);
            source = struct('time', raw(:, 1));
            if size(raw, 2) >= 4
                source.accelBody = raw(:, 2:4);
            end
            if size(raw, 2) >= 7
                source.gyroBody = raw(:, 5:7);
            end
            if size(raw, 2) >= 10
                source.accelWorld = raw(:, 8:10);
            end
        otherwise
            error('ballbotVibrationPlaybackData:unsupportedFile', ...
                'unsupported playback file extension: %s', extension);
    end
end

if ~isstruct(source)
    error('ballbotVibrationPlaybackData:invalidSource', ...
        'playback source must be a struct or a CSV/MAT file');
end

if isfield(source, 'file') && ~isempty(source.file) && ...
        (~isfield(source, 'time') || isempty(source.time))
    playback = ballbotVibrationPlaybackData(source.file);
    playback.enabled = logical(getAlias(source, {'enabled'}, ...
        playback.enabled));
    playback.loop = logical(getAlias(source, {'loop'}, playback.loop));
    playback.meanRemoval = logical(getAlias(source, {'meanRemoval'}, ...
        playback.meanRemoval));
    playback.scale = getAlias(source, {'scale'}, playback.scale);
    playback.plantCouplingEnabled = logical(getAlias(source, ...
        {'plantCouplingEnabled'}, playback.plantCouplingEnabled));
    return
end

playback.enabled = logical(getAlias(source, {'enabled'}, true));
playback.loop = logical(getAlias(source, {'loop'}, false));
playback.meanRemoval = logical(getAlias(source, {'meanRemoval'}, false));
playback.scale = getAlias(source, {'scale'}, 1.0);
playback.plantCouplingEnabled = logical(getAlias(source, ...
    {'plantCouplingEnabled'}, true));
if isfield(source, 'file')
    playback.file = source.file;
end
playback.time = getAlias(source, {'time', 't'}, zeros(0, 1));
playback.accelBody = getAlias(source, ...
    {'accelBody', 'accelerationBody', 'accel', 'acc'}, zeros(0, 3));
playback.gyroBody = getAlias(source, {'gyroBody', 'gyro'}, zeros(0, 3));
playback.accelWorld = getAlias(source, ...
    {'accelWorld', 'floorAccelWorld'}, zeros(0, 3));

playback.time = playback.time(:);
playback.accelBody = orientChannel(playback.accelBody, numel(playback.time));
playback.gyroBody = orientChannel(playback.gyroBody, numel(playback.time));
playback.accelWorld = orientChannel(playback.accelWorld, numel(playback.time));
if isempty(playback.time)
    playback.enabled = false;
    return
end

[timeSorted, order] = sort(playback.time);
playback.time = timeSorted;
playback.accelBody = reorderRows(playback.accelBody, order);
playback.gyroBody = reorderRows(playback.gyroBody, order);
playback.accelWorld = reorderRows(playback.accelWorld, order);
[timeUnique, uniqueIndex] = unique(playback.time, 'sorted');
playback.time = timeUnique;
playback.accelBody = selectRows(playback.accelBody, uniqueIndex);
playback.gyroBody = selectRows(playback.gyroBody, uniqueIndex);
playback.accelWorld = selectRows(playback.accelWorld, uniqueIndex);

if playback.meanRemoval
    playback.accelBody = removeMean(playback.accelBody);
    playback.gyroBody = removeMean(playback.gyroBody);
    playback.accelWorld = removeMean(playback.accelWorld);
end
if playback.scale ~= 1
    playback.accelBody = playback.scale*playback.accelBody;
    playback.gyroBody = playback.scale*playback.gyroBody;
    playback.accelWorld = playback.scale*playback.accelWorld;
end
end

function value = getAlias(source, names, defaultValue)
%GETALIAS First present field from a list of aliases.
value = defaultValue;
for index = 1:numel(names)
    name = names{index};
    if isfield(source, name) && ~isempty(source.(name))
        value = source.(name);
        return
    end
end
end

function samples = orientChannel(samples, sampleCount)
%ORIENTCHANNEL Return an Nx3 channel array.
if isempty(samples)
    samples = zeros(0, 3);
    return
end
if size(samples, 1) ~= sampleCount && size(samples, 2) == sampleCount
    samples = samples.';
end
if size(samples, 1) ~= sampleCount || size(samples, 2) ~= 3
    error('ballbotVibrationPlaybackData:badChannelSize', ...
        'playback channels must be Nx3 and match the time vector');
end
end

function samples = reorderRows(samples, order)
if ~isempty(samples)
    samples = samples(order, :);
end
end

function samples = selectRows(samples, rows)
if ~isempty(samples)
    samples = samples(rows, :);
end
end

function samples = removeMean(samples)
if ~isempty(samples)
    samples = samples - mean(samples, 1);
end
end
