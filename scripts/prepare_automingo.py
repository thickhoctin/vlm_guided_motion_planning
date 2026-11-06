from datasets import load_dataset
from scripts.prepare_driving_vqa import convert_record_to_conversation
from PIL import Image
from itertools import islice

FRAME_KEYS = [
    "image_1",
    "image_2",
    "image_3",
    "image_4",
    "image_5",
]

def prepare_automingo_datasets(frame_keys=("image_3",), max_train_examples=None, max_val_examples=None,):
    # Validate max train example
    if max_train_examples is not None:
        if type(max_train_examples) is not int or max_train_examples <= 0:
            raise ValueError("max_train_examples invalid")
    if max_val_examples is not None:
            if type(max_val_examples) is not int or max_val_examples <= 0:
                raise ValueError("max_val_examples invalid")
    dataset = load_dataset(
        "parquet",
        data_files={
            "train": "data/automingo/data/train-*.parquet",
            "validation": "data/automingo/data/validation-*.parquet",
        }
    )
    train_dataset = dataset["train"]
    val_dataset = dataset["validation"]
    
    # print("Training examples:", len(train_dataset))
    # print("Validation examples:", len(val_dataset))
    train_records = islice(train_dataset, max_train_examples)
    val_records = islice(val_dataset, max_val_examples)

    overlap = set(train_dataset["scene_id"]) & set(val_dataset["scene_id"])

    print("Overlapping scene IDs:", len(overlap))
    train_examples = []
    val_examples = []
    for record in train_records:
        example = convert_automingo_to_conversation(record, frame_keys=frame_keys)
        train_examples.append(example)
    for record in val_records:
        example = convert_automingo_to_conversation(record, frame_keys=frame_keys)
        val_examples.append(example)

    print("Training examples:", len(train_examples))
    print("Validation examples:", len(val_examples))
    return train_examples, val_examples


    

def convert_automingo_to_conversation(record: dict, frame_keys=FRAME_KEYS, max_size=384):
    
    # Extract question, answer, reasoning, image
    question = record["question"].strip()
    answer = record["ground_truth_answer"].strip()
    reasoning = record["ground_truth_reasoning"].strip()
    if not question or not answer or not reasoning:
        raise ValueError("Empty")

    user_content = []
    for i, frame_key in enumerate(frame_keys):
        image = record[frame_key]
        if not isinstance(image, Image.Image):
            raise ValueError("Image is not PIL image")
        rgb_image = image.convert("RGB")
        rgb_image.thumbnail((max_size, max_size))
        frame_number = frame_key.rsplit("_", 1)[1]
        user_content.append({
            "type": "text",
            "text": f"Frame {frame_number}",
        })
        user_content.append({
            "type": "image",
            "image": rgb_image,
        })

    # Prompt
    prompt = (
        f"Analyze the following {len(frame_keys)} driving-scene frames "
        "in chronological order.\n"
        "Answer the question using visual evidence.\n"
        "Do not invent objects, signs, or events.\n\n"
        "REQUIRED RESPONSE FORMAT:\n"
        "Answer: <short answer>\n"
        "Reasoning: <brief explanation>\n\n"
        f"Question: {question}"
    )

    # Build Qwen-compatible messages
    user_content.append({
        "type": "text",
        "text": prompt,
    })
    assitant_response = (
        f"Answer: {answer}\n"
        f"Reasoning: {reasoning}"
    )
    conversation = [
            {
                "role": "user",
                "content" : user_content
            },
            {
                "role": "assistant",
                "content" : [{"type": "text", "text": assitant_response}]
            }
        ]
    return {"messages": conversation}

def main():
    prepare_automingo_datasets()

if __name__ == "__main__":
    main()