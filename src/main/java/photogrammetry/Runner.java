package photogrammetry;

import photogrammetry.colmap.ColmapPipeline;
import photogrammetry.config.PipelineConfig;
import photogrammetry.image.FrameQualityFilter;
import photogrammetry.openmvs.OpenMVSPipeline;
import photogrammetry.pipeline.PointCloudProcessingPipeline;
import photogrammetry.video.FFmpegFrameExtractor;

import java.util.List;

public class Runner {
    public void run(PipelineConfig cfg) {
        try {

            if (cfg.inputType == InputType.PLY) {
                PointCloudProcessingPipeline pcpp = new PointCloudProcessingPipeline();
                pcpp.run(cfg.filePath, InputType.PLY);
            }

            if (cfg.inputType == InputType.VIDEO) {
                System.out.println("=== STEP 1: Extract frames ===");
                FFmpegFrameExtractor extractor = new FFmpegFrameExtractor(cfg.ffmpegPath);
                extractor.extractFrames(cfg.filePath, cfg.rawFramesDir, cfg.targetFps);
            }

            if (cfg.runFiltering && (cfg.inputType == InputType.VIDEO || cfg.inputType == InputType.FOLDER)) {
                System.out.println("=== STEP 2: Filter frames ===");
                FrameQualityFilter filter = new FrameQualityFilter();
                filter.filterFrames(
                        cfg.inputType == InputType.VIDEO ? cfg.rawFramesDir : cfg.filePath,
                        cfg.filteredFramesDir,
                        cfg.blurThreshold,
                        cfg.duplicateThreshold
                );
            }

            if (cfg.runColmap && cfg.inputType != InputType.PLY) {
                System.out.println("=== STEP 3: Run COLMAP pipeline ===");
                ColmapPipeline colmapPipeline = new ColmapPipeline(cfg);
                colmapPipeline.runAll();
                System.out.println("=== DONE ===");
            }

            if (cfg.runMvs && cfg.inputType != InputType.PLY) {
                OpenMVSPipeline openMVSPipeline = new OpenMVSPipeline(cfg);
                openMVSPipeline.runAll();
                System.out.println("=== DONE ===");
                System.out.println("Base COLMAP mesh: " + cfg.meshDir.resolve("meshed-poisson.ply"));
                System.out.println("Improved OpenMVS OBJ: " + cfg.openMvsDir.resolve("model_refined.obj"));
                System.out.println("Improved textured mesh folder: " + cfg.openMvsDir);
                List<String> cmd = List.of(
                        "python",
                        "scripts\\poisson_reconstruct.py"
                );

                ProcessBuilder pb = new ProcessBuilder(cmd);
                pb.inheritIO();
                Process p = pb.start();
                int code = p.waitFor();

                if (code != 0) {
                    throw new RuntimeException("PyMeshLab script failed, exit code: " + code);
                }

                    PointCloudProcessingPipeline pcpp = new PointCloudProcessingPipeline();
                    pcpp.run(cfg.filePath, null);


            }


        } catch (Exception e) {
            e.printStackTrace();
        }
    }
}