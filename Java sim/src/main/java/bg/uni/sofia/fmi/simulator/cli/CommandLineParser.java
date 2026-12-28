package bg.uni.sofia.fmi.simulator.cli;

// Парсва аргументите от командната линия.
public class CommandLineParser {
    private static final String DEFAULT_CONFIG_PATH = "configs/scenarios/experiment_demo.yaml";
    private static final String DEFAULT_EXPERIMENT_CONFIG_PATH = "configs/experiments/fleet_study_encounter.yaml";
    private static final String DEFAULT_OUTPUT_DIRECTORY = "outputs";

    private CommandLineParser() {
    }

    // самото парсване на аргументите. долу в help се вижда какво е прието като вход
    public static CommandLineOptions parse(String[] args) {
        // Стойности по подразбиране
        ExecutionMode executionMode = ExecutionMode.RUN;
        boolean visualization = false;
        String configPath = DEFAULT_CONFIG_PATH;
        String outputDirectory = DEFAULT_OUTPUT_DIRECTORY;

        // Флагове за проверка за повторно подаване на execution mode и path
        boolean executionModeSpecified = false;
        boolean configPathSpecified = false;
        boolean outputDirectorySpecified = false;
        for (int i = 0; i < args.length; i++) {
            String arg = args[i];
            switch (arg.toLowerCase()) {
                case "-r", "--run" -> {
                    if (executionModeSpecified) {
                        throw new IllegalArgumentException("Only one execution mode can be specified: -r or -e.");
                    }
                    executionMode = ExecutionMode.RUN;
                    executionModeSpecified = true;
                }
                case "-e", "--experiment" -> {
                    if (executionModeSpecified) {
                        throw new IllegalArgumentException("Only one execution mode can be specified: -r or -e.");
                    }
                    executionMode = ExecutionMode.EXPERIMENT;
                    executionModeSpecified = true;
                }
                case "-v", "--visualize" -> visualization = true;
                case "-o", "--output" -> {
                    outputDirectory = args[i + 1]; i++;
                    if (outputDirectorySpecified) {
                        throw new IllegalArgumentException("Only one output directory can be specified.");
                    }
                    outputDirectorySpecified = true;
                }
                case "-h", "--help" -> {
                    printHelp();
                    System.exit(0);
                }
                default -> {
                    if (arg.toLowerCase().startsWith("--output=")) {
                        outputDirectory = arg.substring(arg.indexOf('=') + 1);
                        if (outputDirectorySpecified) {
                            throw new IllegalArgumentException("Only one output directory can be specified.");
                        }
                        outputDirectorySpecified = true;
                    } else if (arg.startsWith("-")) {
                        throw new IllegalArgumentException("Unknown option: " + arg);
                    } else if (configPathSpecified) {
                        throw new IllegalArgumentException("Only one configuration path can be specified.");
                    } else {
                        configPath = arg;
                        configPathSpecified = true;
                    }
                }
            }
        }

        // Визуализацията е позволена само при стартиране на единична симулация.
        if (executionMode == ExecutionMode.EXPERIMENT && visualization) {
            throw new IllegalArgumentException("Visualization is not supported in experiment mode.");
        }
        if (executionMode != ExecutionMode.EXPERIMENT && outputDirectorySpecified) {
            throw new IllegalArgumentException("Output directory is only supported in experiment mode.");
        }

        //Ако е експериментален режим, а конфигурационния път не е указан, задаваме стандартен
        if (executionMode == ExecutionMode.EXPERIMENT && !configPathSpecified)
            configPath = DEFAULT_EXPERIMENT_CONFIG_PATH;
        return new CommandLineOptions(executionMode, visualization, configPath, outputDirectory);
    }

    public static void printHelp() {
        System.out.println("""
            
            Autonomous Perimeter Surveillance Simulator
            
            Usage:
              [options] [config-path]
            
            Options:
              -r, --run              Run simulation
              -e, --experiment       Run experiments
              -o, --output <dir>     Experiment output directory
              -v, --visualize        Enable visualization (run mode only)
              -h, --help             Show this help message
            
            Defaults:
              Execution mode:        run
              Visualization:         disabled
              Configuration:         configs/scenarios/example.yaml
              Output directory:      outputs
            
            Examples:
              -r
              -r -v
              -r configs/scenarios/example.yaml
              -e configs/experiments/illustrative.yaml
              -e -o outputs/custom configs/experiments/illustrative.yaml
            
            Notes:
              Only one execution mode (-r or -e) can be specified.
              Only one configuration path can be specified.
              Only one output directory can be specified.
              Visualization is not supported in experiment mode.
              Output directory is only supported in experiment mode.
            """);
    }
}
