package photogrammetry.config;

import photogrammetry.InputType;

import java.nio.file.Path;

public class PipelineConfig {
    public Path filePath;
    public Path rawFramesDir;
    public Path filteredFramesDir;
    public Path colmapDbPath;
    public Path sparseDir;
    public Path denseDir;
    public Path meshDir;

    public Path openMvsDir;
    public Path openMvsBinDir;

    public String ffmpegPath;
    public String colmapPath;

    public double targetFps;
    public double blurThreshold;
    public double duplicateThreshold;

    public int maxImageSize;
    public String cameraModel;
    public boolean useGpu;
    public boolean runExtraction;
    public boolean runFiltering;
    public boolean runColmap;
    public boolean runMvs;
    public boolean isSequential;

    public InputType inputType;

    public static PipelineConfig createDefault(Path filePath, Path workspace, InputType inputType) {
        PipelineConfig cfg = new PipelineConfig();

        cfg.filePath = filePath;
        cfg.rawFramesDir = workspace.resolve("frames_raw");
        cfg.filteredFramesDir = workspace.resolve("frames_filtered");
        cfg.colmapDbPath = workspace.resolve("colmap.db");
        cfg.sparseDir = workspace.resolve("sparse");
        cfg.denseDir = workspace.resolve("dense");
        cfg.meshDir = workspace.resolve("mesh");

        cfg.openMvsDir = workspace.resolve("openmvs");

        cfg.inputType = inputType;

        cfg.ffmpegPath = "src/main/resources/ffmpeg-master-latest-win64-gpl-shared/bin/ffmpeg.exe";
        cfg.colmapPath = "src/main/resources/colmap-x64-windows-cuda/COLMAP.bat";
        cfg.openMvsBinDir = Path.of("src/main/resources/x64/Release");

        cfg.targetFps = 3.0;
        cfg.blurThreshold = 10.0;
        cfg.duplicateThreshold = 3.0;
        cfg.maxImageSize = 2000;
        cfg.cameraModel = "SIMPLE_RADIAL";
        cfg.useGpu = true;

        cfg.runExtraction = true;
        cfg.runFiltering = true;
        cfg.runColmap = true;
        cfg.runMvs = true;

        return cfg;
    }
}