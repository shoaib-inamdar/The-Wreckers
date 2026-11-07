import os
import docx

def process_docx(file_path, output_img_dir="extracted_images"):
    os.makedirs(output_img_dir, exist_ok=True)
    doc = docx.Document(file_path)

    # 1. Read Paragraphs & Headings
    print("--- DOCUMENT TEXT ---")
    for para in doc.paragraphs:
        if para.text.strip():
            print(f"[{para.style.name}] {para.text}")

    # 2. Read Tables cleanly
    print("\n--- TABLES ---")
    for t_idx, table in enumerate(doc.tables):
        print(f"\n[Table {t_idx + 1}]")
        for row in table.rows:
            row_data = [cell.text.strip().replace('\n', ' ') for cell in row.cells]
            print(" | ".join(row_data))

    # 3. Extract Embedded Images
    print("\n--- EXTRACTING IMAGES ---")
    img_idx = 0
    for rel in doc.part.rels.values():
        if "image" in rel.target_ref:
            img_data = rel.target_part.blob
            ext = rel.target_ref.split('.')[-1]
            img_filename = os.path.join(output_img_dir, f"image_{img_idx + 1}.{ext}")
            with open(img_filename, "wb") as f:
                f.write(img_data)
            print(f"Saved: {img_filename}")
            img_idx += 1

if __name__ == "__main__":
    process_docx("Wrecking_Ball_Project_Plan.docx")