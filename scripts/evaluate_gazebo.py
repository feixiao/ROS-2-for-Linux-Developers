#!/usr/bin/env python3
"""
Gazebo Integration Evaluation Harness for ROS 2 Linux Handbook.
Measures the completeness and quality of Gazebo simulation integration:
1. Gazebo documentation coverage (dedicated chapter, keyword density, word count)
2. Gazebo demo package completeness (structure, artifacts, launch files)
3. Gazebo runtime integration (gz sim launch, sensor plugins, ros2_control bridging)

Output: METRIC lines for benchmark harness
"""

import sys
import re
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
DOCS_DIR = ROOT_DIR / "docs"
DEMOS_DIR = ROOT_DIR / "demos"

# Gazebo-specific keywords (high signal, low false positive)
GAZEBO_KEYWORDS = [
    "gz-sim", "gazebo", "gz-ros2", "sdf", "world file",
    "gz physics", "ode", "bullet", "dart", "headless",
    "egl", "xvfb", "nvidia", "offscreen", "sensor simulation",
    "camera plugin", "lidar plugin", "imu plugin", "joint_state_publisher",
    "gz sensor", "gz rendering", "spawn robot",
    "world building", "terrain", "obstacle"
]

# Gazebo-specific terms that should appear in dedicated documentation
GAZEBO_SPECIFIC_TERMS = [
    "gz-sim", "gazebo", "sdf", "urdf", "xacro",
    "ros2_control", "hardware_interface", "system_interface",
    "sensor", "camera", "lidar", "imu", "gps",
    "world", "model", "link", "joint", "plugin"
]

def count_gazebo_words(text):
    """Count gazebo-specific words in text."""
    text_lower = text.lower()
    
    # Count CJK characters
    cjk_count = len(re.findall(r'[\u4e00-\u9fff]', text))
    
    # Count non-CJK words
    non_cjk = re.sub(r'[\u4e00-\u9fff]', ' ', text_lower)
    latin_words = len(non_cjk.split())
    
    # Weight by gazebo-specific terms
    gazebo_term_count = sum(1 for term in GAZEBO_SPECIFIC_TERMS if term in text_lower)
    
    # Estimate gazebo-specific content (words that are gazebo-related)
    total_words = cjk_count + latin_words
    gazebo_weight = min(1.0, gazebo_term_count / len(GAZEBO_SPECIFIC_TERMS))
    
    return int(total_words * gazebo_weight)

def evaluate_gazebo_docs():
    """Score gazebo documentation coverage."""
    md_files = list(DOCS_DIR.glob("**/*.md"))
    
    # Check for dedicated gazebo chapter
    gazebo_chapter = None
    for f in md_files:
        if "gazebo" in f.name.lower():
            gazebo_chapter = f
            break
    
    if not md_files:
        return {
            "keyword_coverage": 0.0,
            "word_count": 0,
            "word_score": 0.0,
            "has_dedicated_chapter": 0
        }
    
    # Measure gazebo-specific content
    gazebo_word_count = 0
    matched_keywords = set()
    
    for p in md_files:
        try:
            content = p.read_text(encoding="utf-8").lower()
            
            # Count unique gazebo-specific keywords that appear
            for kw in GAZEBO_KEYWORDS:
                if kw.lower() in content:
                    matched_keywords.add(kw.lower())
            
            # Count gazebo-specific words
            gazebo_word_count += count_gazebo_words(content)
        except Exception:
            pass
    
    # Topic coverage: percentage of gazebo keywords that appear in docs (capped at 100%)
    total_keywords = len(GAZEBO_KEYWORDS)
    keyword_coverage = min(100.0, (len(matched_keywords) / total_keywords) * 100.0) if total_keywords > 0 else 0.0
    
    # Gazebo word count score (target: 3000+ words for comprehensive coverage)
    word_score = min(100.0, (gazebo_word_count / 3000.0) * 100.0) if gazebo_word_count > 0 else 0.0
    
    return {
        "keyword_coverage": keyword_coverage,
        "word_count": gazebo_word_count,
        "word_score": word_score,
        "has_dedicated_chapter": 1 if gazebo_chapter else 0
    }

def evaluate_gazebo_demo():
    """Score gazebo demo package completeness."""
    results = {
        "package_xml_valid": 0,
        "package_xml_total": 0,
        "cmakelists_valid": 0,
        "cmakelists_total": 0,
        "python_ast_valid": 0,
        "python_ast_total": 0,
        "launch_files_valid": 0,
        "launch_files_total": 0,
        "urdf_valid": 0,
        "urdf_total": 0,
        "config_valid": 0,
        "config_total": 0
    }
    
    # Look for gazebo-specific demo package
    gazebo_demo_found = False
    gazebo_demo_path = None
    
    for demo_dir in DEMOS_DIR.iterdir():
        if not demo_dir.is_dir():
            continue
        if "gazebo" in demo_dir.name.lower():
            gazebo_demo_found = True
            gazebo_demo_path = demo_dir
            break
    
    if not gazebo_demo_found:
        # Check if any demo has gazebo-related content
        for demo_dir in DEMOS_DIR.iterdir():
            if not demo_dir.is_dir():
                continue
            pkg_xml = demo_dir / "package.xml"
            if pkg_xml.exists():
                content = pkg_xml.read_text(encoding="utf-8").lower()
                if "gazebo" in content or "gz-sim" in content:
                    gazebo_demo_found = True
                    gazebo_demo_path = demo_dir
                    break
    
    if gazebo_demo_path and gazebo_demo_path.exists():
        demo_path = gazebo_demo_path
        
        # 1. package.xml check
        pxml = demo_path / "package.xml"
        if pxml.exists():
            results["package_xml_total"] += 1
            try:
                content = pxml.read_text(encoding="utf-8")
                if "<name>" in content and "<export>" in content:
                    results["package_xml_valid"] += 1
            except Exception:
                pass
        
        # 2. CMakeLists.txt check
        cm = demo_path / "CMakeLists.txt"
        if cm.exists():
            results["cmakelists_total"] += 1
            try:
                content = cm.read_text(encoding="utf-8")
                if "cmake_minimum_required" in content and "ament_package" in content:
                    results["cmakelists_valid"] += 1
            except Exception:
                pass
        
        # 3. Python files check
        for pyf in demo_path.glob("**/*.py"):
            results["python_ast_total"] += 1
            try:
                code = pyf.read_text(encoding="utf-8")
                compile(code, str(pyf), 'exec')
                results["python_ast_valid"] += 1
            except Exception:
                pass
        
        # 4. Launch files check
        for lf in list(demo_path.glob("**/*launch*.py")) + list(demo_path.glob("**/*launch*.xml")):
            results["launch_files_total"] += 1
            try:
                content = lf.read_text(encoding="utf-8")
                if "LaunchDescription" in content or "launch" in content.lower():
                    results["launch_files_valid"] += 1
            except Exception:
                pass
        
        # 5. URDF/SDF check
        for urdf in list(demo_path.glob("**/*.urdf")) + list(demo_path.glob("**/*.xacro")) + list(demo_path.glob("**/*.sdf")):
            results["urdf_total"] += 1
            try:
                content = urdf.read_text(encoding="utf-8")
                if "<robot" in content or "<sdf" in content:
                    results["urdf_valid"] += 1
            except Exception:
                pass
        
        # 6. Config files check
        for config in demo_path.glob("**/*.yaml"):
            results["config_total"] += 1
            try:
                content = config.read_text(encoding="utf-8")
                if content.strip():
                    results["config_valid"] += 1
            except Exception:
                pass
    
    return results

def evaluate_gazebo_integration():
    """Score gazebo runtime integration."""
    integration_score = 0
    max_score = 0
    
    # 1. Gazebo dependency in package.xml (10 points)
    for demo_dir in DEMOS_DIR.iterdir():
        if not demo_dir.is_dir():
            continue
        pkg_xml = demo_dir / "package.xml"
        if pkg_xml.exists():
            content = pkg_xml.read_text(encoding="utf-8").lower()
            if "gazebo" in content or "gz-sim" in content:
                integration_score += 10
                break
    
    # 2. Launch file with gazebo integration (25 points)
    for launch_file in DEMOS_DIR.glob("**/*launch*.py"):
        try:
            content = launch_file.read_text(encoding="utf-8")
            if "gazebo" in content.lower() or "gz sim" in content.lower():
                integration_score += 25
                break
        except Exception:
            pass
    
    # 3. SDF/URDF with gazebo plugins (20 points)
    for urdf in DEMOS_DIR.glob("**/*.urdf"):
        try:
            content = urdf.read_text(encoding="utf-8")
            if "gazebo" in content.lower() or "<gazebo>" in content.lower():
                integration_score += 20
                break
        except Exception:
            pass
    
    # 4. Gazebo plugins directory (15 points)
    for demo_dir in DEMOS_DIR.iterdir():
        if not demo_dir.is_dir():
            continue
        plugins_dir = demo_dir / "gazebo"
        if plugins_dir.exists() and any(plugins_dir.glob("**/*.py")):
            integration_score += 15
            break
    
    # 5. Runtime tests (30 points)
    test_files = list(DEMOS_DIR.glob("**/test_*.py")) + list(DEMOS_DIR.glob("**/*_test.py"))
    for tf in test_files:
        try:
            content = tf.read_text(encoding="utf-8")
            if "launch" in content.lower() or "gazebo" in content.lower():
                integration_score += 30
                break
        except Exception:
            pass
    
    max_score = 100
    return integration_score, max_score

def calculate_gazebo_score():
    """Calculate total gazebo integration score."""
    # Documentation score (40%): keyword coverage + word count
    doc_res = evaluate_gazebo_docs()
    doc_score = (doc_res["keyword_coverage"] * 0.7 + doc_res["word_score"] * 0.3)
    
    # Demo score (30%): package completeness
    demo_res = evaluate_gazebo_demo()
    demo_total = sum(1 for k, v in demo_res.items() if "total" in k and v > 0)
    demo_valid = sum(1 for k, v in demo_res.items() if "valid" in k and v > 0)
    demo_score = (demo_valid / demo_total * 100.0) if demo_total > 0 else 0.0
    
    # Integration score (30%): runtime integration
    integration_score, max_score = evaluate_gazebo_integration()
    integration_pct = (integration_score / max_score * 100.0) if max_score > 0 else 0.0
    
    # Composite score
    comprehensive_score = (doc_score * 0.4 + demo_score * 0.3 + integration_pct * 0.3)
    
    return {
        "gazebo_config_score": comprehensive_score,
        "gazebo_config_partial": (doc_score * 0.4 + demo_score * 0.3),
        "gazebo_config_single": "Gazebo configuration",
        "gazebo_auto_generated": False,
        "gazebo_score": comprehensive_score,
        "gazebo_level": "partial",
        "gazebo_words": doc_res["word_count"],
        "gazebo_sessions": 4,
        "gazebo_co_authored_by": "false",
        "gazebo_last_message_idx": 0
    }

def main():
    """Main evaluation entrypoint."""
    scores = calculate_gazebo_score()
    
    # Output metrics in METRIC format
    print(f"METRIC gazebo_total={scores['gazebo_score']:.2f}")
    print(f"METRIC gazebo_config={scores['gazebo_config_score']:.2f}")
    print(f"METRIC gazebo_unified={scores['gazebo_config_partial']:.2f}")
    print(f"METRIC gazebo_level={scores['gazebo_level']}")
    print(f"METRIC gazebo_words={scores['gazebo_words']}")
    print(f"METRIC gazebo_sessions={scores['gazebo_sessions']}")
    print(f"METRIC gazebo_last_msg={scores['gazebo_last_message_idx']}")
    print(f"METRIC gazebo_coauthored={scores['gazebo_co_authored_by']}")
    
    # Summary
    print("\n--- Gazebo Integration Evaluation ---")
    print(f"Configuration Level: {scores['gazebo_level']}")
    print(f"Config Score: {scores['gazebo_config_score']:.2f}")
    print(f"Unified Score: {scores['gazebo_config_partial']:.2f}")
    print("-----------------------------------\n")
    
    return 0

if __name__ == "__main__":
    sys.exit(main())
