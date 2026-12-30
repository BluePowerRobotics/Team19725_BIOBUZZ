/** Values frozen by the AutoEditor Java contract. */
export const SCHEMA = 'team19725.auto-program.v1';
export const API_VERSION = 1;
export const NAMESPACE = 'auto-editor';

export const PARAM_TYPES = ['number', 'integer', 'boolean', 'string', 'enum'] as const;
export const APPLY_MODES = ['live', 'nextNode', 'restart'] as const;
export const REF_KINDS = ['none', 'path', 'pose'] as const;
export const EDGE_EVENTS = ['ON_DONE', 'ON_TIMEOUT'] as const;

export const MAX_SAFE_MAGNITUDE = 9_000_000_000_000_000;
export const MAX_SEQUENCE_LEAVES = 4096;
export const MAX_SEQUENCE_DEPTH = 32;
export const MAX_INCLUDE_BYTES = 2 * 1024 * 1024;
export const MAX_INCLUDES = 16;
export const MAX_UNCONDITIONAL_STEPS = 512;

export const PROGRAM_EXTENSION = '.autoprogram.json';
export const PATH_EXTENSION = '.pp.json';

export const PROGRAM_FILE_ACCEPT = '.autoprogram.json,.json';
export const PATH_FILE_ACCEPT = '.pp.json,.json';

export const DEFAULT_PACKAGE = 'org.firstinspires.ftc.teamcode.Auto.Generated';
