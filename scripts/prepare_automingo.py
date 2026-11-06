from datasets import load_dataset
from scripts.prepare_driving_vqa import convert_record_to_conversation
from PIL import Image
from itertools import islice
from functools import partial

FRAME_KEYS = [
    "image_1",
    "image_2",
    "image_3",
    "image_4",
    "image_5",
]

def prepare_automingo_datasets(frame_keys=("image_3",), max_train_examples=None, max_val_examples=None, max_size=384):
    # Validate limits.
    for name, limit in (
        ("max_train_examples", max_train_examples),
        ("max_val_examples", max_val_examples),
    ):
        if limit is not None:
            if type(limit) is not int or limit <= 0:
                raise ValueError(f"{name} must be a positive integer")

    if max_size <= 0:
        raise ValueError("max_size must be positive")
    # 1. Load Parquet into Hugging Face datasets.
    dataset = load_dataset(
        "parquet",
        data_files={
            "train": "data/automingo/data/train-*.parquet",
            "validation": "data/automingo/data/validation-*.parquet",
        },
    )
    train_dataset = dataset["train"]
    val_dataset = dataset["validation"]

    # 2. Check scene overlap BEFORE removing metadata columns.
    train_ids = set(train_dataset["scene_id"])
    val_ids = set(val_dataset["scene_id"])
    overlap = train_ids & val_ids

    print("Overlapping scene IDs:", len(overlap))
    
    # 3. Limit record counts without decoding every image.
    if max_train_examples is not None:
        n = min(max_train_examples, len(train_dataset))
        train_dataset = train_dataset.select(range(n))

    if max_val_examples is not None:
        n = min(max_val_examples, len(val_dataset))
        val_dataset = val_dataset.select(range(n))

    # 4. Keep ONLY the fields required by the converter.
    # Unselected image columns are not needed.
    required_columns = [
        "question",
        "ground_truth_answer",
        "ground_truth_reasoning",
        *frame_keys,
    ]

    train_dataset = train_dataset.select_columns(
        required_columns
    )
    val_dataset = val_dataset.select_columns(
        required_columns
    )

    # 5. Create a reusable lazy transformation.
    transform = partial(
        convert_automingo_batch,
        frame_keys=tuple(frame_keys),
        max_size=max_size,
    )

    # 6. Attach the transform without processing all records.
    train_examples = train_dataset.with_transform(transform)
    val_examples = val_dataset.with_transform(transform)

    print("Training examples:", len(train_examples))
    print("Validation examples:", len(val_examples))
    print("Lazy image loading: enabled")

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


def convert_automingo_batch(batch, frame_keys, max_size=384):
    """
    Called lazily by Hugging Face Dataset.with_transform().

    Input:
        Dictionary of columns, each containing a list.

    Output:
        Dictionary containing a list of Qwen conversations.
    """
    conversations = []

    num_records = len(batch["question"])

    for i in range(num_records):
        # Convert column-oriented batch into one record.
        record = {
            key: values[i]
            for key, values in batch.items()
        }

        # Reuse the existing, tested converter.
        example = convert_automingo_to_conversation(
            record,
            frame_keys=frame_keys,
            max_size=max_size,
        )

        conversations.append(example["messages"])

    return {"messages": conversations}

def main():
    prepare_automingo_datasets()

if __name__ == "__main__":
    main()